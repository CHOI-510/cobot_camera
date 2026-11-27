from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def compressed_preview(stream, transport, *, color=False):
    topic = f"/camera/{stream}/image_raw"
    enabled = AndSubstitution(
        LaunchConfiguration("enable_ros"), LaunchConfiguration("enable_compressed")
    )
    if color:
        enabled = AndSubstitution(enabled, LaunchConfiguration("enable_compressed_color"))
    return Node(
        package="image_transport",
        executable="republish",
        name=f"{stream}_compressor",
        output="screen",
        condition=IfCondition(enabled),
        parameters=[{
            "in_transport": "raw",
            "out_transport": transport,
            f"qos_overrides.{topic}.subscription.reliability": "best_effort",
            f"qos_overrides.{topic}.subscription.depth": 1,
        }],
        remappings=[
            ("in", topic),
            (f"out/{transport}", f"{topic}/{transport}"),
        ],
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enable_ros", default_value="true"),
        DeclareLaunchArgument("enable_udp", default_value="true"),
        DeclareLaunchArgument("enable_compressed", default_value="true"),
        DeclareLaunchArgument("enable_compressed_color", default_value="false"),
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
        compressed_preview("top_view", "compressed", color=True),
        compressed_preview("side_view", "compressed", color=True),
        compressed_preview("robot_view", "compressed", color=True),
        compressed_preview("robot_depth", "compressedDepth"),
    ])
