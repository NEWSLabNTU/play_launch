# Issue #71: a non-ASCII byte must not fail a parse under a C locale → café
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="demo_nodes_cpp",
            executable="listener",
            name="listener_py",
            parameters=[{"greeting": "señor"}],
        ),
    ])
