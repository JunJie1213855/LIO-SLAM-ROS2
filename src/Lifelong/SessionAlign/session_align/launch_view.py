"""Launch actions shared by the alignment job and its saved-result viewer."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration


def viewer_arguments(default_voxel='0.2'):
    return [
        DeclareLaunchArgument('voxel_size', default_value=default_voxel,
                              description='Display voxel size in metres; 0 displays all saved points for standard Sessions'),
        DeclareLaunchArgument('color_by', default_value='layer', choices=['layer', 'intensity', 'height'],
                              description='Point coloring: layer, intensity, or map-frame height'),
        DeclareLaunchArgument('scan_stride', default_value='1', description='Display every Nth scan'),
        DeclareLaunchArgument('point_size', default_value='1.0', description='Initial point size in pixels'),
        DeclareLaunchArgument('alpha', default_value='0.45', description='Initial point cloud opacity'),
    ]


def viewer_actions(source, path):
    executable = Path(get_package_prefix('session_align')) / 'lib/session_align/session_view'
    viewer = ExecuteProcess(
        cmd=[str(executable), source, str(path), '--voxel-size', LaunchConfiguration('voxel_size'),
             '--color-by', LaunchConfiguration('color_by'),
             '--scan-stride', LaunchConfiguration('scan_stride'),
             '--point-size', LaunchConfiguration('point_size'), '--alpha', LaunchConfiguration('alpha')],
        output='screen',
    )

    def finished(event, context):
        if event.returncode and not context.is_shutdown:
            raise RuntimeError(f'Iridescence viewer failed with exit code {event.returncode}')

    return [RegisterEventHandler(OnProcessExit(target_action=viewer, on_exit=finished)), viewer]
