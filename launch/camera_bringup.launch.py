from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enable_ros", default_value="true"),
        DeclareLaunchArgument("enable_udp", default_value="true"),
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([
            FindPackageShare("cobot_camera"), "config", "streaming.yaml",
        ])),
        Node(
            package="cobot_camera",
            executable="camera_manager",
            name="camera_manager",
            output="screen",
            parameters=[
                LaunchConfiguration("config"),
                {
                    name: ParameterValue(LaunchConfiguration(name), value_type=bool)
                    for name in ("enable_ros", "enable_udp")
                },
            ],
        ),
    ])
