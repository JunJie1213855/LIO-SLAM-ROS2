"""Convert an existing OctoMap; parameters live in config/map_conversion.yaml."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('navmap_ros'), 'config', 'map_conversion.yaml'])),
        DeclareLaunchArgument('octomap_topic', default_value='/octomap_binary'),
        DeclareLaunchArgument('map_topic', default_value='/mapUGV'),
        DeclareLaunchArgument('uav_map_topic', default_value='/mapUAV'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        Node(package='navmap_ros', executable='map_conversion_oct_node',
             name='map_conversion', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             remappings=[('/octomap', LaunchConfiguration('octomap_topic')),
                         ('/mapUGV', LaunchConfiguration('map_topic')),
                         ('/mapUAV', LaunchConfiguration('uav_map_topic'))]),
    ])
