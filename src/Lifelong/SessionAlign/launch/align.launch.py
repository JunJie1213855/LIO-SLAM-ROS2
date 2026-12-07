"""Run an alignment and view its result in Iridescence."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from session_align.launch_view import viewer_actions, viewer_arguments
from session_align.stages import stage_config


def align(context):
    config = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    options = stage_config('align', config)
    show = IfCondition(LaunchConfiguration('visualize')).evaluate(context)
    binary = Path(get_package_prefix('session_align')) / 'lib/session_align/session_align'
    job = ExecuteProcess(cmd=[str(binary), '--config', str(config)], output='screen')

    def finished(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f'Alignment failed with exit code {event.returncode}')
        return viewer_actions('--alignment', options.output / 'alignment.yaml') if show else []

    return [RegisterEventHandler(OnProcessExit(target_action=job, on_exit=finished)), job]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', description='Alignment task YAML'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Legacy alias for visualize; selects whether Iridescence opens'),
        DeclareLaunchArgument('visualize', default_value=LaunchConfiguration('rviz'),
                              choices=['true', 'false'], description='Open Iridescence after alignment'),
        *viewer_arguments(),
        OpaqueFunction(function=align),
    ])
