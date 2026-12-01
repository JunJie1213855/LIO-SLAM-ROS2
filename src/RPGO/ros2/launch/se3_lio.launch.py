"""SE(3)-LIO + RPGO; defaults to the UrbanNav Velodyne/IMU configuration."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lio = FindPackageShare('se3_lio')
    backend = FindPackageShare('rpgo')
    config = lambda name: PathJoinSubstitution([backend, 'config', name])
    arguments = [
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution(
            [lio, 'config', 'urbannav.yaml'])),
        *[DeclareLaunchArgument(name, default_value='') for name in ('descriptor', 'session_dir', 'enable_loop_closing')],
        DeclareLaunchArgument('backend_config', default_value=config('slam.yaml')),
        DeclareLaunchArgument('registration_config', default_value=config('loop_outdoor_gicp.yaml')),
        DeclareLaunchArgument('adapter_config', default_value=config('se3_lio.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution(
            [backend, 'rviz', 'se3_lio.rviz'])),
        DeclareLaunchArgument('save_map_path', default_value='maps/se3_lio_urbannav/optimized_map.pcd'),
        DeclareLaunchArgument('save_map_voxel_size', default_value='0.2'),
        DeclareLaunchArgument('save_map_on_shutdown', default_value='true', choices=['true', 'false']),
    ]
    # Both nodes use the same fixed frame contract: map -> world -> base_link.
    # Only RPGO publishes map -> world; LIO remains continuous in world.
    frontend = Node(
        package='se3_lio', executable='lio_node', name='se3_lio_node', output='screen',
        parameters=[LaunchConfiguration('sensor_config'), {
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'odom_frame_id': 'world', 'body_frame_id': 'base_link',
        }],
    )
    forwarded = {name: LaunchConfiguration(name) for name in (
        'descriptor', 'session_dir', 'enable_loop_closing',
        'backend_config', 'registration_config', 'adapter_config', 'use_sim_time',
        'rviz', 'rviz_config', 'save_map_path', 'save_map_voxel_size', 'save_map_on_shutdown',
    )}
    forwarded.update({
        'input_mode': 'topics', 'cloud_coordinates': 'body',
        'odom_topic': '/local/odometry', 'cloud_topic': '/local/cloud_registered_body',
        'map_frame_id': 'map', 'odom_frame_id': 'world', 'body_frame_id': 'base_link',
    })
    return LaunchDescription([*arguments, frontend, IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([backend, 'launch', 'rpgo.launch.py'])),
        launch_arguments=forwarded.items(),
    )])
