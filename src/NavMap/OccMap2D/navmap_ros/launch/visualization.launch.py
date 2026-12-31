"""Open only the NavMap RViz viewer for an existing LIO/RPGO pipeline."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _viewer(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    suffix = '_uav' if value('map_view') == 'uav' else ''
    config = value('rviz_config') or os.path.join(
        get_package_share_directory('navmap_ros'), 'rviz', value('mode') + suffix + '.rviz')
    return [Node(
        package='rviz2', executable='rviz2', name='navmap_rviz', output='screen',
        arguments=['-d', config],
        parameters=[{'use_sim_time': value('use_sim_time') == 'true'}],
        remappings=[('/map', value('map_topic')), ('/mapUAV', value('uav_map_topic')),
                    ('/plan', value('path_in')),
                    ('/plan_3d', value('path_out'))])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='rpgo', choices=['lio', 'rpgo']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=''),
        DeclareLaunchArgument('map_topic', default_value='/map', description='UGV occupancy grid (upstream /mapUGV)'),
        DeclareLaunchArgument('uav_map_topic', default_value='/mapUAV'),
        DeclareLaunchArgument('map_view', default_value='ugv', choices=['ugv', 'uav']),
        DeclareLaunchArgument('path_in', default_value='/plan'),
        DeclareLaunchArgument('path_out', default_value='/plan_3d'),
        OpaqueFunction(function=_viewer),
    ])
