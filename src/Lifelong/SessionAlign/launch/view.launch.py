"""Show an existing Session or alignment result in RViz."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_view(context):
    session = LaunchConfiguration('session').perform(context)
    alignment = LaunchConfiguration('alignment').perform(context)
    if bool(session) == bool(alignment):
        raise ValueError('Set exactly one of session:=<Session directory> or alignment:=<alignment.yaml>')
    path = Path(session or alignment).expanduser().resolve()
    if not (path.is_dir() if session else path.is_file()):
        raise ValueError(f'Input path does not exist: {path}')
    package = 'session_align'
    executable = Path(get_package_prefix(package)) / 'lib' / package / 'session_display'
    display = ExecuteProcess(cmd=[str(executable), 'align', '--session' if session else '--alignment',
                                  str(path)], output='screen')
    profile = Path(get_package_share_directory(package)) / 'rviz' / 'align.rviz'
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', str(profile)], output='screen')

    def display_exit(event, context):
        if event.returncode and not context.is_shutdown:
            raise RuntimeError(f'Session display failed with exit code {event.returncode}')
        return []

    return [
        RegisterEventHandler(OnProcessExit(target_action=display, on_exit=display_exit)),
        RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=[
            EmitEvent(event=Shutdown(reason='RViz closed'))])),
        display, rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session', default_value='', description='Saved RPGO Session directory'),
        DeclareLaunchArgument('alignment', default_value='', description='Saved alignment.yaml'),
        OpaqueFunction(function=start_view),
    ])
