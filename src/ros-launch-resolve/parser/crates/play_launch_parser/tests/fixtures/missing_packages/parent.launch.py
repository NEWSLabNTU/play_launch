import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('mp_missing_py_params'), 'config', 'talker.yaml')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare('mp_missing_py_launch'), '/launch/a.launch.py'])),
        Node(package='demo_nodes_cpp', executable='talker', name='talker',
             parameters=[params]),
    ])
