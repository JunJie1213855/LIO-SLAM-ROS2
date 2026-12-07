"""Show a saved Session or alignment result in Iridescence."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from session_align.launch_view import viewer_actions, viewer_arguments


def start_view(context):
    session = LaunchConfiguration('session').perform(context)
    alignment = LaunchConfiguration('alignment').perform(context)
    if bool(session) == bool(alignment):
        raise ValueError('Set exactly one of session:=<Session directory> or alignment:=<alignment.yaml>')
    path = Path(session or alignment).expanduser().resolve()
    if not (path.is_dir() if session else path.is_file()):
        raise ValueError(f'Input path does not exist: {path}')
    return viewer_actions('--session' if session else '--alignment', path)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session', default_value='', description='Saved RPGO Session directory'),
        DeclareLaunchArgument('alignment', default_value='', description='Saved alignment.yaml'),
        *viewer_arguments(),
        OpaqueFunction(function=start_view),
    ])
