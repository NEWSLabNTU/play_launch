# A composable node's parameter file with an integer key: stock
# ros2 launch fails building the LoadNode request with
# TypeError: 'int' object is not iterable.

import os

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    return LaunchDescription([
        ComposableNodeContainer(
            name='container', namespace='',
            package='rclcpp_components', executable='component_container',
            composable_node_descriptions=[
                ComposableNode(package='demo_nodes_cpp',
                               plugin='demo_nodes_cpp::Talker', name='gate',
                               parameters=[os.path.join(HERE, 'params.yaml')]),
            ]),
    ])
