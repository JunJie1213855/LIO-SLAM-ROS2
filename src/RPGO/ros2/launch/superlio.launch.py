"""Optional convenience composition; the generic backend also supports other LIOs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    lio = FindPackageShare('super_lio_slam')
    backend = FindPackageShare('rpgo')
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value='') for name in ('descriptor', 'session_dir', 'enable_loop_closing')],
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([lio, 'config', 'common/vlp32.yaml'])),
        DeclareLaunchArgument('registration_config', default_value=PathJoinSubstitution([backend, 'config', 'loop_outdoor_gicp.yaml'])),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([lio, 'launch', 'lio.launch.py'])),
            launch_arguments={'sensor_config': LaunchConfiguration('sensor_config'), 'rviz': 'false'}.items())], scoped=True),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([backend, 'launch', 'rpgo.launch.py'])),
            launch_arguments={'input_mode': 'topics', 'cloud_coordinates': 'odom', 'rviz': LaunchConfiguration('rviz'),
                              **{name: LaunchConfiguration(name) for name in ('descriptor', 'session_dir', 'enable_loop_closing')}}.items()),
    ])
