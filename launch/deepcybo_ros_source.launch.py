#!/usr/bin/env python3
"""Start the DeepCybo body and hand ROS input nodes together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


PACKAGE_NAME = "deepcybo_ros_source"


def generate_launch_description():
    package_share = get_package_share_directory(PACKAGE_NAME)
    default_params_file = f"{package_share}/config/deepcybo_ros_source.yaml"

    body_host = LaunchConfiguration("body_host")
    body_port = LaunchConfiguration("body_port")
    hand_host = LaunchConfiguration("hand_host")
    hand_port = LaunchConfiguration("hand_port")
    hand_stale_timeout = LaunchConfiguration("hand_stale_timeout_sec")
    body_params_file = LaunchConfiguration("body_params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "body_host",
                default_value="0.0.0.0",
                description="Address for the body TCP listener.",
            ),
            DeclareLaunchArgument(
                "body_port",
                default_value="5016",
                description="Port for the body TCP listener.",
            ),
            DeclareLaunchArgument(
                "hand_host",
                default_value="0.0.0.0",
                description="Address for the hand TCP listener.",
            ),
            DeclareLaunchArgument(
                "hand_port",
                default_value="5017",
                description="Port for the hand TCP listener.",
            ),
            DeclareLaunchArgument(
                "hand_stale_timeout_sec",
                default_value="0.25",
                description="Maximum age of a hand command before publication stops.",
            ),
            DeclareLaunchArgument(
                "body_params_file",
                default_value=default_params_file,
                description="Parameter YAML file for the body source node.",
            ),
            Node(
                package=PACKAGE_NAME,
                executable="deepcybo_ros_source_node",
                name="deepcybo_ros_source_node",
                output="screen",
                parameters=[
                    body_params_file,
                    {
                        "bind_address": body_host,
                        "tcp_port": ParameterValue(body_port, value_type=int),
                    },
                ],
            ),
            Node(
                package=PACKAGE_NAME,
                executable="deepcybo_hand_command_bridge.py",
                name="deepcybo_hand_command_bridge",
                output="screen",
                arguments=[
                    "--host",
                    hand_host,
                    "--port",
                    hand_port,
                    "--stale-timeout-sec",
                    hand_stale_timeout,
                ],
            ),
        ]
    )
