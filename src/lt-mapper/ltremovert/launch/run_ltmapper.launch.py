from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('removert'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'params_ltmapper.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='removert', executable='removert_removert', name='removert',
             parameters=[LaunchConfiguration('params_file')], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'launch' / 'removert_visualization.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
