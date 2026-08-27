# DeepCybo ROS Source

This controller-host package receives 20D DeepCybo body targets over TCP,
applies independent per-joint Ruckig trajectories at 100 Hz, and publishes the
established PrimeU human raw body topics. Ruckig is re-based from the measured
arm/neck JointState and measured waist RPY whenever fresh feedback arrives. It
has no 60D trajectory bridge.

`deepcybo_ros_source_node` does not subscribe to Manus and does not publish
hand commands.  The separate TCP hand bridge exclusively publishes the human
left and right hand command topics.

Build and start both bridges on the controller after the normal
`primeu_hybrid` launch:

```bash
cd /home/lzq/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select deepcybo_ros_source
source install/setup.bash

ros2 run deepcybo_ros_source deepcybo_ros_source_node --ros-args \
  --params-file /home/lzq/ros2_ws/src/deepcybo_ros_source/config/deepcybo_ros_source.yaml

python3 /home/lzq/ros2_ws/src/wuji-retargeting/example/deepcybo_hand_command_bridge.py \
  --host 0.0.0.0 --port 5017 --stale-timeout-sec 0.25
```

Body values are published to `/primeu/control/human/raw/*`; waist RPY is
published to `/waist_parallel_ik_node/target_rpy`; hand values are published to
the matching human raw hand topics.  TCP disconnect, malformed input, or stale
input stops the affected publication and never synthesizes a command.
Body publication additionally requires complete, fresh measured arm, neck, and
waist state. Feedback recovery starts a new trajectory from the measured pose
instead of resuming the previous command trajectory.
