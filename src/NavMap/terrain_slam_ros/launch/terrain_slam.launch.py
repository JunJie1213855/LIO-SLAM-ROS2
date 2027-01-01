"""Deskewed SuperLIO scans to local terrain and slam_toolbox."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('terrain_slam_ros')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            share, 'rviz', 'terrain.rviz'])),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_lio', default_value='true'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            share, 'config', 'terrain_airy.yaml'])),
        DeclareLaunchArgument('slam_config', default_value=PathJoinSubstitution([
            share, 'config', 'slam_toolbox_airy.yaml'])),
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([
            FindPackageShare('super_lio_slam'), 'config', 'common', 'robosense_airy.yaml'])),
        Node(package='super_lio_slam', executable='super_lio_node', name='super_lio_node',
             condition=IfCondition(LaunchConfiguration('start_lio')),
             parameters=[LaunchConfiguration('sensor_config'), config, clock], output='screen'),
        Node(package='terrain_slam_ros', executable='terrain_scan_node', name='terrain_scan',
             parameters=[config, clock], output='screen'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             condition=IfCondition(LaunchConfiguration('start_slam')),
             parameters=[LaunchConfiguration('slam_config'), clock], output='screen'),
        Node(package='rviz2', executable='rviz2', name='terrain_rviz',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config'),
                        '-f', IfElseSubstitution(LaunchConfiguration('start_slam'), 'map', 'odom_2d')],
             parameters=[clock], output='screen'),
    ])
