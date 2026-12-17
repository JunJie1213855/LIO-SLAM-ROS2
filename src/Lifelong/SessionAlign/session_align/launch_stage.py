from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

from .stages import stage_config
from .launch_view import viewer_actions, viewer_arguments


def offline_launch(stage):
    def setup(context):
        config = str(Path(LaunchConfiguration('config').perform(context)).expanduser().resolve())
        options = stage_config(stage, config)
        show = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        binaries = Path(get_package_prefix('session_align')) / 'lib/session_align'
        command = [str(binaries / 'session_process'), stage]
        command += ['--config', config]
        actions = []
        if show:
            temporary = TemporaryDirectory(prefix='slam-rviz-')
            directory = Path(temporary.name)
            if stage == 'ba' and options.visualization == 'live':
                command += ['--preview', str(directory)]
            rviz = Node(package='rviz2', executable='rviz2', arguments=[
                '-d', str(Path(get_package_share_directory('session_align')) / 'rviz' / f'{stage}.rviz')])
            publisher = ExecuteProcess(cmd=[str(binaries / 'session_display'), stage, config, str(directory)],
                                       output='screen')
            closed = False
            complete = False

            def on_close(event, context):
                nonlocal closed
                closed = True
                if complete and not context.is_shutdown:
                    return [EmitEvent(event=Shutdown(reason='RViz closed'))]

            def on_display_exit(event, context):
                if event.returncode and not context.is_shutdown:
                    raise RuntimeError(f'RViz data publisher failed ({event.returncode})')

            actions.extend([RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=on_close)),
                            RegisterEventHandler(OnProcessExit(target_action=publisher, on_exit=on_display_exit)),
                            rviz, publisher])

        def finished(event, context):
            nonlocal complete
            if context.is_shutdown:
                return
            if event.returncode:
                raise RuntimeError(f'{stage} failed with exit code {event.returncode}')
            if show:
                complete = True
                # Keep the private run directory alive until launch exits.
                (Path(temporary.name) / 'complete').touch()
                if closed:
                    return [EmitEvent(event=Shutdown(reason='Processing complete'))]

        job = ExecuteProcess(cmd=command, output='screen')
        return [RegisterEventHandler(OnProcessExit(target_action=job, on_exit=finished)), *actions, job]

    return LaunchDescription([DeclareLaunchArgument('config', description='Stage YAML file'),
                              DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
                              OpaqueFunction(function=setup)])


def launch_session_stage(stage):
    """Run one batch job and present its standard Session on success."""
    def start(context):
        config = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
        options = stage_config(stage, config)
        show = IfCondition(LaunchConfiguration('visualize')).evaluate(context)
        binaries = Path(get_package_prefix('session_align')) / 'lib/session_align'
        command = ([str(binaries / 'session_align')] if stage == 'align'
                   else [str(binaries / 'session_process'), stage])
        job = ExecuteProcess(cmd=[*command, '--config', str(config)], output='screen')

        def finished(event, context):
            if context.is_shutdown:
                return []
            if event.returncode:
                raise RuntimeError(f'{stage} failed with exit code {event.returncode}')
            return viewer_actions('--session', options.output) if show else []

        return [RegisterEventHandler(OnProcessExit(target_action=job, on_exit=finished)), job]

    return LaunchDescription([
        DeclareLaunchArgument('config', description=f'{stage} task YAML'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Legacy alias for visualize'),
        DeclareLaunchArgument('visualize', default_value=LaunchConfiguration('rviz'),
                              choices=['true', 'false'], description='Open Iridescence after processing'),
        *viewer_arguments(default_voxel='0.0' if stage == 'update' else '0.2'),
        OpaqueFunction(function=start),
    ])
