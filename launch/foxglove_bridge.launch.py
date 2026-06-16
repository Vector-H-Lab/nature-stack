from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            parameters=[{
                "address": "0.0.0.0",
                "port": 8766,
                "send_buffer_limit": 10000000,
            }],
            output="screen",
        ),
    ])
