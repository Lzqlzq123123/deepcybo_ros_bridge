cmake_minimum_required(VERSION 3.8)
project(deepcybo_ros_source)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ruckig REQUIRED)

add_executable(deepcybo_ros_source_node src/deepcybo_ros_source_node.cpp)
ament_target_dependencies(deepcybo_ros_source_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)
target_link_libraries(deepcybo_ros_source_node ruckig::ruckig)

install(TARGETS
  deepcybo_ros_source_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/deepcybo_hand_command_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
