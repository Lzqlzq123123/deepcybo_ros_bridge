// Copyright 2026 PrimeU
// SPDX-License-Identifier: Apache-2.0

// Receive DeepCybo's fixed 20D TCP body frame and feed the existing human raw
// topics. Hands deliberately do not appear in this node: Manus->Wuji owns them.

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ruckig/ruckig.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace deepcybo_ros_source
{

namespace
{

constexpr size_t kBodyDofs = 20;
constexpr size_t kArmDofs = 7;
constexpr size_t kShoulderElbowDofs = 4;
constexpr size_t kWristDofs = kArmDofs - kShoulderElbowDofs;
constexpr size_t kNeckDofs = 3;
constexpr size_t kMeasuredJointDofs = 2 * kArmDofs + kNeckDofs;
constexpr size_t kFrameBytes = 100;
constexpr uint32_t kProtocolVersion = 1;
constexpr uint32_t kPayloadBytes = 80;
constexpr std::array<uint8_t, 4> kMagic{{'D', 'C', 'B', '1'}};

using SteadyTime = std::chrono::steady_clock::time_point;

bool isLittleEndian()
{
  const uint16_t value = 1;
  return *reinterpret_cast<const uint8_t *>(&value) == 1;
}

uint32_t readUint32LE(const uint8_t * data)
{
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) |
         (static_cast<uint32_t>(data[3]) << 24);
}

uint64_t readUint64LE(const uint8_t * data)
{
  uint64_t value = 0;
  for (size_t index = 0; index < 8; ++index) {
    value |= static_cast<uint64_t>(data[index]) << (8 * index);
  }
  return value;
}

float readFloat32LE(const uint8_t * data)
{
  const uint32_t raw = readUint32LE(data);
  float value = 0.0F;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

bool finiteArray(const std::array<double, kBodyDofs> & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  });
}

std::string socketError(const std::string & prefix)
{
  return prefix + ": " + std::strerror(errno);
}

std::vector<std::string> defaultFeedbackJointNames()
{
  return {
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_pitch_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_pitch_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
    "neck_yaw_joint",
    "neck_roll_joint",
    "neck_pitch_joint",
  };
}

}  // namespace

class DeepCyboRosSourceNode : public rclcpp::Node
{
public:
  DeepCyboRosSourceNode()
  : Node("deepcybo_ros_source_node"), ruckig_(0.01)
  {
    static_assert(sizeof(float) == 4, "DeepCybo TCP protocol requires 32-bit float");
    static_assert(std::numeric_limits<float>::is_iec559, "DeepCybo TCP protocol requires IEEE-754 float");
    if (!isLittleEndian()) {
      throw std::runtime_error("DeepCybo TCP protocol requires a little-endian controller");
    }

    bind_address_ = declare_parameter<std::string>("bind_address", "0.0.0.0");
    tcp_port_ = declare_parameter<int>("tcp_port", 5016);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 100.0);
    target_stale_timeout_sec_ = declare_parameter<double>("target_stale_timeout_sec", 0.25);
    state_stale_timeout_sec_ = declare_parameter<double>("state_stale_timeout_sec", 0.25);
    joint_state_topic_ = declare_parameter<std::string>(
      "joint_state_topic", "/joint_state_broadcaster/joint_states");
    waist_rpy_topic_ = declare_parameter<std::string>(
      "waist_rpy_topic", "/waist_parallel_ik_node/current_rpy");
    feedback_joint_names_ = declare_parameter<std::vector<std::string>>(
      "feedback_joint_names", defaultFeedbackJointNames());
    left_arm_topic_ = declare_parameter<std::string>(
      "left_arm_topic", "/primeu/control/human/raw/left_arm_commands");
    right_arm_topic_ = declare_parameter<std::string>(
      "right_arm_topic", "/primeu/control/human/raw/right_arm_commands");
    neck_topic_ = declare_parameter<std::string>(
      "neck_topic", "/primeu/control/human/raw/neck_commands");
    waist_target_topic_ = declare_parameter<std::string>(
      "waist_target_topic", "/waist_parallel_ik_node/target_rpy");

    configureLimits();
    validateParameters();
    ruckig_.delta_time = 1.0 / publish_rate_hz_;

    left_arm_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(left_arm_topic_, 10);
    right_arm_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(right_arm_topic_, 10);
    neck_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(neck_topic_, 10);
    waist_target_pub_ = create_publisher<geometry_msgs::msg::Vector3>(waist_target_topic_, 10);
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, rclcpp::QoS(10),
      std::bind(&DeepCyboRosSourceNode::onJointState, this, std::placeholders::_1));
    waist_rpy_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      waist_rpy_topic_, rclcpp::QoS(10),
      std::bind(&DeepCyboRosSourceNode::onWaistRpy, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&DeepCyboRosSourceNode::onPublishTick, this));

    const int server_fd = openServerSocket();
    if (server_fd < 0) {
      throw std::runtime_error("failed to start DeepCybo TCP listener");
    }
    listen_fd_.store(server_fd);
    tcp_thread_ = std::thread(&DeepCyboRosSourceNode::runTcpServer, this, server_fd);
    RCLCPP_INFO(
      get_logger(),
      "DeepCybo TCP source listens on %s:%d and publishes measured-state body commands at %.1f Hz.",
      bind_address_.c_str(), tcp_port_, publish_rate_hz_);
  }

  ~DeepCyboRosSourceNode() override
  {
    stop_requested_.store(true);
    const int listen_fd = listen_fd_.exchange(-1);
    if (listen_fd >= 0) {
      shutdown(listen_fd, SHUT_RDWR);
      close(listen_fd);
    }
    if (tcp_thread_.joinable()) {
      tcp_thread_.join();
    }
  }

private:
  void configureLimits()
  {
    const double arm_velocity = declare_parameter<double>("arm_max_velocity_rad_s", 3.5);
    const double arm_acceleration = declare_parameter<double>("arm_max_acceleration_rad_s2", 20.0);
    const double arm_jerk = declare_parameter<double>("arm_max_jerk_rad_s3", 100.0);
    const double wrist_velocity = declare_parameter<double>("wrist_max_velocity_rad_s", 3.0);
    const double wrist_acceleration =
      declare_parameter<double>("wrist_max_acceleration_rad_s2", 14.0);
    const double wrist_jerk = declare_parameter<double>("wrist_max_jerk_rad_s3", 50.0);
    const double neck_velocity = declare_parameter<double>("neck_max_velocity_rad_s", 1.2);
    const double neck_acceleration = declare_parameter<double>("neck_max_acceleration_rad_s2", 8.0);
    const double neck_jerk = declare_parameter<double>("neck_max_jerk_rad_s3", 50.0);
    const double waist_velocity = declare_parameter<double>("waist_max_velocity_rad_s", 0.5);
    const double waist_acceleration = declare_parameter<double>("waist_max_acceleration_rad_s2", 4.0);
    const double waist_jerk = declare_parameter<double>("waist_max_jerk_rad_s3", 20.0);

    const auto assign_group = [this](size_t begin, size_t count, double velocity,
      double acceleration, double jerk) {
        if (!std::isfinite(velocity) || velocity <= 0.0 ||
          !std::isfinite(acceleration) || acceleration <= 0.0 ||
          !std::isfinite(jerk) || jerk <= 0.0)
        {
          throw std::runtime_error("all Ruckig limits must be finite and positive");
        }
        for (size_t index = begin; index < begin + count; ++index) {
          input_.max_velocity[index] = velocity;
          max_velocity_[index] = velocity;
          input_.max_acceleration[index] = acceleration;
          input_.max_jerk[index] = jerk;
        }
      };
    assign_group(0, kShoulderElbowDofs, arm_velocity, arm_acceleration, arm_jerk);
    assign_group(kShoulderElbowDofs, kWristDofs, wrist_velocity, wrist_acceleration, wrist_jerk);
    assign_group(kArmDofs, kShoulderElbowDofs, arm_velocity, arm_acceleration, arm_jerk);
    assign_group(
      kArmDofs + kShoulderElbowDofs, kWristDofs, wrist_velocity, wrist_acceleration, wrist_jerk);
    assign_group(14, kNeckDofs, neck_velocity, neck_acceleration, neck_jerk);
    assign_group(17, kNeckDofs, waist_velocity, waist_acceleration, waist_jerk);
    // A slow waist must not extend the arm trajectory duration.
    input_.synchronization = ruckig::Synchronization::None;
  }

  void validateParameters() const
  {
    if (bind_address_.empty()) {
      throw std::runtime_error("parameter 'bind_address' must not be empty");
    }
    if (tcp_port_ < 1 || tcp_port_ > 65535) {
      throw std::runtime_error("parameter 'tcp_port' must be in 1..65535");
    }
    if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0) {
      throw std::runtime_error("parameter 'publish_rate_hz' must be finite and positive");
    }
    if (!std::isfinite(target_stale_timeout_sec_) || target_stale_timeout_sec_ <= 0.0) {
      throw std::runtime_error("target stale timeout must be finite and positive");
    }
    if (!std::isfinite(state_stale_timeout_sec_) || state_stale_timeout_sec_ <= 0.0) {
      throw std::runtime_error("state stale timeout must be finite and positive");
    }
    if (joint_state_topic_.empty() || waist_rpy_topic_.empty()) {
      throw std::runtime_error("measured-state feedback topics must not be empty");
    }
    if (feedback_joint_names_.size() != kMeasuredJointDofs) {
      throw std::runtime_error("feedback_joint_names must contain exactly 17 names");
    }
    const std::set<std::string> unique_names(
      feedback_joint_names_.begin(), feedback_joint_names_.end());
    if (unique_names.size() != feedback_joint_names_.size() ||
      std::any_of(feedback_joint_names_.begin(), feedback_joint_names_.end(),
        [](const std::string & name) {return name.empty();}))
    {
      throw std::runtime_error("feedback_joint_names must be non-empty and unique");
    }
    for (const auto & topic : {left_arm_topic_, right_arm_topic_, neck_topic_}) {
      if (topic.empty()) {
        throw std::runtime_error("body output topics must not be empty");
      }
    }
    if (waist_target_topic_.empty()) {
      throw std::runtime_error("parameter 'waist_target_topic' must not be empty");
    }
  }

  void invalidateJointFeedback(const char * reason)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      have_joint_feedback_ = false;
      trajectory_reset_requested_ = true;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", reason);
  }

  void onJointState(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    std::array<size_t, kMeasuredJointDofs> source_indices{};
    for (size_t target_index = 0; target_index < feedback_joint_names_.size(); ++target_index) {
      const auto & expected_name = feedback_joint_names_[target_index];
      std::optional<size_t> source_index;
      for (size_t index = 0; index < message->name.size(); ++index) {
        if (message->name[index] != expected_name) {
          continue;
        }
        if (source_index.has_value()) {
          invalidateJointFeedback("Measured JointState contains a duplicate required joint.");
          return;
        }
        source_index = index;
      }
      if (!source_index.has_value() || *source_index >= message->position.size()) {
        invalidateJointFeedback("Measured JointState is missing a required joint position.");
        return;
      }
      source_indices[target_index] = *source_index;
    }

    const auto now = std::chrono::steady_clock::now();
    std::array<double, kMeasuredJointDofs> positions{};
    std::array<double, kMeasuredJointDofs> supplied_velocities{};
    bool complete_velocity = true;
    for (size_t target_index = 0; target_index < kMeasuredJointDofs; ++target_index) {
      const size_t source_index = source_indices[target_index];
      const double position = message->position[source_index];
      if (!std::isfinite(position)) {
        invalidateJointFeedback("Measured JointState contains a non-finite position.");
        return;
      }
      positions[target_index] = position;
      if (source_index >= message->velocity.size() ||
        !std::isfinite(message->velocity[source_index]))
      {
        complete_velocity = false;
      } else {
        supplied_velocities[target_index] = message->velocity[source_index];
      }
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    const double dt = have_joint_feedback_ ?
      std::chrono::duration<double>(now - joint_feedback_time_).count() : 0.0;
    for (size_t index = 0; index < kMeasuredJointDofs; ++index) {
      double velocity = 0.0;
      if (complete_velocity) {
        velocity = supplied_velocities[index];
      } else if (have_joint_feedback_ && dt > 1.0e-6 && dt <= state_stale_timeout_sec_) {
        velocity = (positions[index] - measured_body_[index]) / dt;
      }
      measured_body_[index] = positions[index];
      measured_velocity_[index] = std::clamp(
        velocity, -max_velocity_[index], max_velocity_[index]);
    }
    joint_feedback_time_ = now;
    have_joint_feedback_ = true;
  }

  void onWaistRpy(const geometry_msgs::msg::Vector3::SharedPtr message)
  {
    const std::array<double, 3> waist{{message->x, message->y, message->z}};
    if (!std::all_of(waist.begin(), waist.end(), [](double value) {return std::isfinite(value);})) {
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        have_waist_feedback_ = false;
        trajectory_reset_requested_ = true;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Measured waist RPY contains a non-finite value.");
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(data_mutex_);
    const double dt = have_waist_feedback_ ?
      std::chrono::duration<double>(now - waist_feedback_time_).count() : 0.0;
    for (size_t axis = 0; axis < waist.size(); ++axis) {
      const size_t index = kMeasuredJointDofs + axis;
      double velocity = 0.0;
      if (have_waist_feedback_ && dt > 1.0e-6 && dt <= state_stale_timeout_sec_) {
        velocity = (waist[axis] - measured_body_[index]) / dt;
      }
      measured_body_[index] = waist[axis];
      measured_velocity_[index] = std::clamp(
        velocity, -max_velocity_[index], max_velocity_[index]);
    }
    waist_feedback_time_ = now;
    have_waist_feedback_ = true;
  }

  void onPublishTick()
  {
    std::array<double, kBodyDofs> target{};
    std::array<double, kBodyDofs> measured{};
    std::array<double, kBodyDofs> measured_velocity{};
    const auto now = std::chrono::steady_clock::now();
    bool target_fresh = false;
    bool joint_feedback_fresh = false;
    bool waist_feedback_fresh = false;
    bool reset_requested = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      target_fresh = have_target_ &&
        std::chrono::duration<double>(now - target_time_).count() <= target_stale_timeout_sec_;
      joint_feedback_fresh = have_joint_feedback_ &&
        std::chrono::duration<double>(now - joint_feedback_time_).count() <=
        state_stale_timeout_sec_;
      waist_feedback_fresh = have_waist_feedback_ &&
        std::chrono::duration<double>(now - waist_feedback_time_).count() <=
        state_stale_timeout_sec_;
      if (!target_fresh) {
        have_target_ = false;
      }
      if (!joint_feedback_fresh) {
        have_joint_feedback_ = false;
      }
      if (!waist_feedback_fresh) {
        have_waist_feedback_ = false;
      }
      if (target_fresh && joint_feedback_fresh && waist_feedback_fresh) {
        target = target_body_;
        measured = measured_body_;
        measured_velocity = measured_velocity_;
        reset_requested = trajectory_reset_requested_;
        trajectory_reset_requested_ = false;
      } else {
        trajectory_reset_requested_ = true;
      }
    }

    if (!target_fresh || !joint_feedback_fresh || !waist_feedback_fresh) {
      have_output_ = false;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Body output waiting: target=%s joint_feedback=%s waist_feedback=%s.",
        target_fresh ? "fresh" : "missing/stale",
        joint_feedback_fresh ? "fresh" : "missing/stale",
        waist_feedback_fresh ? "fresh" : "missing/stale");
      return;
    }
    if (!finiteArray(target) || !finiteArray(measured) || !finiteArray(measured_velocity)) {
      have_output_ = false;
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Refusing non-finite body target or feedback.");
      return;
    }

    if (!have_output_ || reset_requested) {
      ruckig_.reset();
      input_.current_position = measured;
      input_.current_velocity = measured_velocity;
      input_.current_acceleration.fill(0.0);
      output_.new_position = measured;
      output_.new_velocity = measured_velocity;
      output_.new_acceleration.fill(0.0);
      output_.time = 0.0;
      have_output_ = true;
    }

    input_.target_position = target;
    input_.target_velocity.fill(0.0);
    input_.target_acceleration.fill(0.0);
    const auto result = ruckig_.update(input_, output_);
    if (result < 0) {
      ruckig_.reset();
      have_output_ = false;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        trajectory_reset_requested_ = true;
      }
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Ruckig failed with result %d; suppressing body output.",
        static_cast<int>(result));
      return;
    }

    publishBody(output_.new_position);
    input_.current_position = output_.new_position;
    input_.current_velocity = output_.new_velocity;
    input_.current_acceleration = output_.new_acceleration;
  }

  void publishBody(const std::array<double, kBodyDofs> & body)
  {
    left_arm_pub_->publish(makeArray(body, 0, kArmDofs));
    right_arm_pub_->publish(makeArray(body, 7, kArmDofs));
    neck_pub_->publish(makeArray(body, 14, kNeckDofs));
    geometry_msgs::msg::Vector3 waist;
    waist.x = body[17];
    waist.y = body[18];
    waist.z = body[19];
    waist_target_pub_->publish(waist);
  }

  static std_msgs::msg::Float64MultiArray makeArray(
    const std::array<double, kBodyDofs> & body, size_t offset, size_t count)
  {
    std_msgs::msg::Float64MultiArray message;
    message.data.assign(body.begin() + static_cast<std::ptrdiff_t>(offset),
      body.begin() + static_cast<std::ptrdiff_t>(offset + count));
    return message;
  }

  void runTcpServer(int server_fd)
  {
    int client_fd = -1;
    std::vector<uint8_t> receive_buffer;
    bool have_sequence = false;
    uint64_t last_sequence = 0;

    while (!stop_requested_.load()) {
      pollfd fds[2]{};
      fds[0].fd = server_fd;
      fds[0].events = POLLIN;
      nfds_t count = 1;
      if (client_fd >= 0) {
        fds[count].fd = client_fd;
        fds[count].events = POLLIN | POLLERR | POLLHUP;
        ++count;
      }
      const int polled = poll(fds, count, 100);
      if (polled < 0) {
        if (errno == EINTR) {
          continue;
        }
        if (!stop_requested_.load()) {
          RCLCPP_ERROR(get_logger(), "%s", socketError("TCP poll failed").c_str());
        }
        break;
      }
      if (polled == 0) {
        continue;
      }
      if (fds[0].revents & POLLIN) {
        const int replacement = acceptClient(server_fd);
        if (replacement >= 0) {
          closeClient(&client_fd, &receive_buffer, &have_sequence);
          client_fd = replacement;
          last_sequence = 0;
          RCLCPP_INFO(get_logger(), "DeepCybo TCP client connected.");
          // A replacement client owns subsequent input. Do not process a
          // stale readiness bit that belongs to the just-closed connection.
          continue;
        }
      }
      if (client_fd < 0 || count < 2 || !(fds[1].revents & (POLLIN | POLLERR | POLLHUP))) {
        continue;
      }
      if (fds[1].revents & (POLLERR | POLLHUP)) {
        RCLCPP_WARN(get_logger(), "DeepCybo TCP client disconnected; stopping body raw output.");
        closeClient(&client_fd, &receive_buffer, &have_sequence);
        continue;
      }

      uint8_t incoming[512];
      const ssize_t received = recv(client_fd, incoming, sizeof(incoming), 0);
      if (received <= 0) {
        RCLCPP_WARN(get_logger(), "DeepCybo TCP receive ended; stopping body raw output.");
        closeClient(&client_fd, &receive_buffer, &have_sequence);
        continue;
      }
      receive_buffer.insert(receive_buffer.end(), incoming, incoming + received);
      while (client_fd >= 0 && receive_buffer.size() >= kFrameBytes) {
        std::array<uint8_t, kFrameBytes> frame{};
        std::copy_n(receive_buffer.begin(), kFrameBytes, frame.begin());
        receive_buffer.erase(receive_buffer.begin(), receive_buffer.begin() + kFrameBytes);
        const auto decoded = decodeFrame(frame, have_sequence, last_sequence);
        if (!decoded.has_value()) {
          RCLCPP_WARN(get_logger(), "Invalid DeepCybo TCP frame; stopping body raw output.");
          closeClient(&client_fd, &receive_buffer, &have_sequence);
          break;
        }
        last_sequence = decoded->first;
        have_sequence = true;
        storeTarget(decoded->second);
      }
    }
    closeClient(&client_fd, &receive_buffer, &have_sequence);
    const int owned_fd = listen_fd_.exchange(-1);
    if (owned_fd >= 0) {
      close(owned_fd);
    }
  }

  int openServerSocket()
  {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;
    addrinfo * addresses = nullptr;
    const std::string port = std::to_string(tcp_port_);
    const int resolved = getaddrinfo(bind_address_.c_str(), port.c_str(), &hints, &addresses);
    if (resolved != 0) {
      RCLCPP_ERROR(get_logger(), "Cannot resolve TCP bind address %s: %s", bind_address_.c_str(), gai_strerror(resolved));
      return -1;
    }

    int result_fd = -1;
    for (addrinfo * address = addresses; address != nullptr; address = address->ai_next) {
      const int candidate = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
      if (candidate < 0) {
        continue;
      }
      int enabled = 1;
      setsockopt(candidate, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
      if (bind(candidate, address->ai_addr, address->ai_addrlen) == 0 && listen(candidate, 1) == 0) {
        result_fd = candidate;
        break;
      }
      close(candidate);
    }
    freeaddrinfo(addresses);
    if (result_fd < 0) {
      RCLCPP_ERROR(get_logger(), "%s", socketError("Cannot bind DeepCybo TCP listener").c_str());
    }
    return result_fd;
  }

  int acceptClient(int server_fd)
  {
    sockaddr_storage address{};
    socklen_t address_length = sizeof(address);
    const int client = accept(server_fd, reinterpret_cast<sockaddr *>(&address), &address_length);
    if (client < 0) {
      if (!stop_requested_.load() && errno != EINTR) {
        RCLCPP_WARN(get_logger(), "%s", socketError("DeepCybo TCP accept failed").c_str());
      }
      return -1;
    }
    int enabled = 1;
    setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
    return client;
  }

  std::optional<std::pair<uint64_t, std::array<double, kBodyDofs>>> decodeFrame(
    const std::array<uint8_t, kFrameBytes> & frame, bool have_sequence, uint64_t last_sequence) const
  {
    if (!std::equal(kMagic.begin(), kMagic.end(), frame.begin()) ||
      readUint32LE(frame.data() + 4) != kProtocolVersion ||
      readUint32LE(frame.data() + 16) != kPayloadBytes)
    {
      return std::nullopt;
    }
    const uint64_t sequence = readUint64LE(frame.data() + 8);
    if (have_sequence && sequence <= last_sequence) {
      return std::nullopt;
    }
    std::array<double, kBodyDofs> body{};
    for (size_t index = 0; index < kBodyDofs; ++index) {
      body[index] = static_cast<double>(readFloat32LE(frame.data() + 20 + index * 4));
    }
    if (!finiteArray(body)) {
      return std::nullopt;
    }
    return std::make_pair(sequence, body);
  }

  void storeTarget(const std::array<double, kBodyDofs> & target)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_body_ = target;
    target_time_ = std::chrono::steady_clock::now();
    have_target_ = true;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Received DeepCybo body target (20D)."
    );
  }

  void closeClient(int * client_fd, std::vector<uint8_t> * receive_buffer, bool * have_sequence)
  {
    if (*client_fd >= 0) {
      shutdown(*client_fd, SHUT_RDWR);
      close(*client_fd);
      *client_fd = -1;
    }
    receive_buffer->clear();
    *have_sequence = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      have_target_ = false;
      trajectory_reset_requested_ = true;
    }
  }

  std::string bind_address_;
  int tcp_port_ = 5016;
  double publish_rate_hz_ = 100.0;
  double target_stale_timeout_sec_ = 0.25;
  double state_stale_timeout_sec_ = 0.25;
  std::string joint_state_topic_;
  std::string waist_rpy_topic_;
  std::vector<std::string> feedback_joint_names_;
  std::string left_arm_topic_;
  std::string right_arm_topic_;
  std::string neck_topic_;
  std::string waist_target_topic_;

  std::mutex data_mutex_;
  std::array<double, kBodyDofs> target_body_{};
  std::array<double, kBodyDofs> measured_body_{};
  std::array<double, kBodyDofs> measured_velocity_{};
  std::array<double, kBodyDofs> max_velocity_{};
  SteadyTime target_time_{};
  SteadyTime joint_feedback_time_{};
  SteadyTime waist_feedback_time_{};
  bool have_target_ = false;
  bool have_joint_feedback_ = false;
  bool have_waist_feedback_ = false;
  bool trajectory_reset_requested_ = true;
  bool have_output_ = false;

  ruckig::Ruckig<kBodyDofs> ruckig_;
  ruckig::InputParameter<kBodyDofs> input_;
  ruckig::OutputParameter<kBodyDofs> output_;

  std::atomic<bool> stop_requested_{false};
  std::atomic<int> listen_fd_{-1};
  std::thread tcp_thread_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_arm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_arm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr neck_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr waist_target_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr waist_rpy_sub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace deepcybo_ros_source

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<deepcybo_ros_source::DeepCyboRosSourceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
