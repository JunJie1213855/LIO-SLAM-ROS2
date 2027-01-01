"""Lift a 2D planner path using the OccMap2D height map."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('navmap_ros'), 'config', 'path_conversion.yaml'])),
        DeclareLaunchArgument('path_in', default_value='/plan'),
        DeclareLaunchArgument('path_out', default_value='/plan_3d'),
        DeclareLaunchArgument('height_map_topic', default_value='/heightMap'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        Node(package='navmap_ros', executable='path_converter_node',
             name='path_converter', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             remappings=[('pathIn', LaunchConfiguration('path_in')),
                         ('pathOut', LaunchConfiguration('path_out')),
                         ('heightMap', LaunchConfiguration('height_map_topic'))]),
    ])
