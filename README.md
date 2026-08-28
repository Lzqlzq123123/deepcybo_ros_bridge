# DeepCybo ROS Source

This controller-host package receives 20D DeepCybo body targets over TCP,
applies independent per-joint Ruckig trajectories at 100 Hz, and publishes the
established PrimeU human raw body topics. Ruckig is re-based from the measured
arm/neck JointState and measured waist RPY whenever fresh feedback arrives. It
has no 60D trajectory bridge.

`deepcybo_ros_source_node` does not subscribe to Manus. The package also
installs a separate TCP hand bridge, which exclusively publishes the human
left and right hand command topics.

Build and start both bridges on the controller after the normal
`primeu_hybrid` launch:

```bash
cd /home/lzq/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select deepcybo_ros_source
source install/setup.bash

ros2 launch deepcybo_ros_source deepcybo_ros_source.launch.py
```

The default listeners are body `0.0.0.0:5016` and hand `0.0.0.0:5017`. Override
them per launch when needed:

```bash
ros2 launch deepcybo_ros_source deepcybo_ros_source.launch.py \
  body_host:=192.168.1.20 body_port:=6016 \
  hand_host:=192.168.1.20 hand_port:=6017 \
  hand_stale_timeout_sec:=0.5
```

Use `body_params_file:=/path/to/params.yaml` to replace the body node's
parameter file while keeping the launch-managed TCP address and port.

Body values are published to `/primeu/control/human/raw/*`; waist RPY is
published to `/waist_parallel_ik_node/target_rpy`; hand values are published to
the matching human raw hand topics.  TCP disconnect, malformed input, or stale
input stops the affected publication and never synthesizes a command.
Body publication additionally requires complete, fresh measured arm, neck, and
waist state. Feedback recovery starts a new trajectory from the measured pose
instead of resuming the previous command trajectory.
