"""Start Airy SuperLIO, optional RPGO, and navigation map generation together."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _pipeline(context):
    share = FindPackageShare('navmap_ros')
    actions = [Node(
        package='super_lio_slam', executable='super_lio_node', name='super_lio_node', output='screen',
        parameters=[LaunchConfiguration('sensor_config'), LaunchConfiguration('config'), {
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])]
    if LaunchConfiguration('mode').perform(context) == 'rpgo':
        rpgo = FindPackageShare('rpgo')
        actions.append(GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([rpgo, 'launch', 'rpgo.launch.py'])),
            launch_arguments={
                'backend_config': LaunchConfiguration('backend_config'),
                'registration_config': LaunchConfiguration('registration_config'),
                'adapter_config': LaunchConfiguration('rpgo_config'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'session_dir': LaunchConfiguration('session_dir'),
                'rviz': 'false',
            }.items())]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'navmap.launch.py'])),
        launch_arguments={name: LaunchConfiguration(name) for name in (
            'mode', 'config', 'map_config', 'path_config', 'use_sim_time', 'octomap_topic',
            'map_topic', 'uav_map_topic', 'map_view', 'convert_path', 'path_in', 'path_out',
            'rviz', 'rviz_config')}.items()))
    return actions


def generate_launch_description():
    share = FindPackageShare('navmap_ros')
    rpgo = FindPackageShare('rpgo')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='lio', choices=['lio', 'rpgo']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([
            FindPackageShare('super_lio_slam'), 'config', 'common', 'robosense_airy.yaml'])),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([share, 'config', 'robosense_airy.yaml'])),
        DeclareLaunchArgument('map_config', default_value=PathJoinSubstitution([share, 'config', 'map_conversion.yaml'])),
        DeclareLaunchArgument('path_config', default_value=PathJoinSubstitution([share, 'config', 'path_conversion.yaml'])),
        DeclareLaunchArgument('rpgo_config', default_value=PathJoinSubstitution([share, 'config', 'rpgo_robosense_airy.yaml'])),
        DeclareLaunchArgument('backend_config', default_value=PathJoinSubstitution([rpgo, 'config', 'backend', 'slam.yaml'])),
        DeclareLaunchArgument('registration_config', default_value=PathJoinSubstitution([rpgo, 'config', 'registration', 'loop_indoor_gicp.yaml'])),
        DeclareLaunchArgument('session_dir', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value='', description='Empty selects the NavMap LIO/RPGO RViz profile'),
        DeclareLaunchArgument('octomap_topic', default_value='/navmap/octomap_binary'),
        DeclareLaunchArgument('map_topic', default_value='/map', description='UGV occupancy grid (upstream /mapUGV)'),
        DeclareLaunchArgument('uav_map_topic', default_value='/mapUAV'),
        DeclareLaunchArgument('map_view', default_value='ugv', choices=['ugv', 'uav']),
        DeclareLaunchArgument('convert_path', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('path_in', default_value='/plan'),
        DeclareLaunchArgument('path_out', default_value='/plan_3d'),
        OpaqueFunction(function=_pipeline),
    ])
