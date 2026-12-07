"""Show a saved Session, alignment, or map update in Iridescence."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from session_align.launch_view import viewer_actions, viewer_arguments


def start_view(context):
    inputs = {name: LaunchConfiguration(name).perform(context) for name in ('session', 'alignment', 'update')}
    selected = [(name, value) for name, value in inputs.items() if value]
    if len(selected) != 1:
        raise ValueError('Set exactly one of session:=, alignment:=, or update:=')
    source, value = selected[0]
    path = Path(value).expanduser().resolve()
    if not (path.is_dir() if source == 'session' else path.is_file()):
        raise ValueError(f'Input path does not exist: {path}')
    return viewer_actions(f'--{source}', path)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session', default_value='', description='Saved RPGO Session directory'),
        DeclareLaunchArgument('alignment', default_value='', description='Saved alignment.yaml'),
        DeclareLaunchArgument('update', default_value='', description='Saved Removert result update.yaml'),
        *viewer_arguments(),
        OpaqueFunction(function=start_view),
    ])
