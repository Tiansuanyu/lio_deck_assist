from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    input_topic = LaunchConfiguration("input_topic")
    output_topic = LaunchConfiguration("output_topic")
    odom_topic = LaunchConfiguration("odom_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "input_topic",
            default_value="/controller",
            description="SteamDeck raw 7-float controller topic.",
        ),
        DeclareLaunchArgument(
            "output_topic",
            default_value="/t0x0303_deck",
            description="ARES USB 0x0303 output topic after LIO assist.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/lio/robo/odom",
            description="Super-LIO odometry topic used as the real MID360 yaw source.",
        ),
        Node(
            package="lio_deck_assist",
            executable="lio_deck_assist_node",
            name="lio_deck_assist_node",
            output="screen",
            parameters=[{
                "input_topic": input_topic,
                "output_topic": output_topic,
                "odom_topic": odom_topic,
            }],
        ),
    ])
