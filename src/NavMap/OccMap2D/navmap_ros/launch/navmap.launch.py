"""Connect an existing LIO (+ optional RPGO) to OccMap2D."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _nodes(context):
    optimized = LaunchConfiguration('mode').perform(context) == 'rpgo'
    frame = 'map' if optimized else 'world'
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [
        Node(package='navmap_ros', executable='navmap_octomap_node', name='navmap_octomap',
             output='screen', parameters=[LaunchConfiguration('config'), clock, {
                 'pose_source': 'optimized_path' if optimized else 'odometry', 'map_frame': frame,
                 'octomap_topic': LaunchConfiguration('octomap_topic')}]),
        Node(package='navmap_ros', executable='map_conversion_oct_node', name='map_conversion',
             output='screen', parameters=[LaunchConfiguration('map_config'), clock, {'map_frame': frame}],
             remappings=[('/octomap', LaunchConfiguration('octomap_topic')),
                         ('/mapUGV', LaunchConfiguration('map_topic')),
                         ('/mapUAV', LaunchConfiguration('uav_map_topic'))]),
        Node(package='navmap_ros', executable='path_converter_node', name='path_converter',
             output='screen', condition=IfCondition(LaunchConfiguration('convert_path')),
             parameters=[LaunchConfiguration('path_config'), clock],
             remappings=[('pathIn', LaunchConfiguration('path_in')),
                         ('pathOut', LaunchConfiguration('path_out'))]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('navmap_ros'), 'launch', 'visualization.launch.py'])),
            condition=IfCondition(LaunchConfiguration('rviz')),
            launch_arguments={name: LaunchConfiguration(name) for name in (
                'mode', 'use_sim_time', 'rviz_config', 'map_topic', 'uav_map_topic',
                'map_view', 'path_in', 'path_out')}.items()),
    ]


def generate_launch_description():
    share = FindPackageShare('navmap_ros')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='lio', choices=['lio', 'rpgo']),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([share, 'config', 'robosense_airy.yaml'])),
        DeclareLaunchArgument('map_config', default_value=PathJoinSubstitution([share, 'config', 'map_conversion.yaml'])),
        DeclareLaunchArgument('path_config', default_value=PathJoinSubstitution([share, 'config', 'path_conversion.yaml'])),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('octomap_topic', default_value='/navmap/octomap_binary'),
        DeclareLaunchArgument('map_topic', default_value='/map', description='UGV occupancy grid (upstream /mapUGV)'),
        DeclareLaunchArgument('uav_map_topic', default_value='/mapUAV'),
        DeclareLaunchArgument('map_view', default_value='ugv', choices=['ugv', 'uav'],
                              description='Initially visible RViz map; both maps are always produced'),
        DeclareLaunchArgument('convert_path', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('path_in', default_value='/plan'),
        DeclareLaunchArgument('path_out', default_value='/plan_3d'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
