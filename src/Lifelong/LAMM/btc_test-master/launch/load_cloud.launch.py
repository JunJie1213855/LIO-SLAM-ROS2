from pathlib import Path
import math
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("btc_loop"))

    def start(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        def directory(name):
            return str(Path(arg(name)).expanduser().resolve()) + "/"

        show_rviz = arg("rviz").lower() == "true"
        parameters = {
            "root_dir": directory("root_dir"), "load_dir": directory("load_dir"),
            "data_num": int(arg("data_num")), "setting_path": arg("setting_path"),
            "is_rgb": arg("is_rgb").lower() == "true",
            "is_body": arg("is_body").lower() == "true",
            "keep_alive": show_rviz,
            "display_voxel_size": float(arg("display_voxel_size")),
            "icp_threshold": 0.55, "calc_gt_enable": False, "data_name": "1",
        }
        rviz_path = share / "rviz_cfg" / "viewer.rviz"
        temporary_config = None
        if show_rviz:
            # Center the initial view on the corrected trajectories, which may
            # be far from the original session origin. This does not alter data.
            config = yaml.safe_load(rviz_path.read_text())
            positions = []
            for session in range(parameters["data_num"]):
                poses = Path(parameters["load_dir"]) / "pose_correct" / f"{session}.txt"
                if not poses.is_file():
                    continue
                for row in poses.read_text().splitlines():
                    values = row.split()
                    if len(values) == 8:
                        xyz = [float(v) for v in values[1:4]]
                        if all(math.isfinite(v) for v in xyz):
                            positions.append(xyz)
            if positions:
                lower = [min(p[axis] for p in positions) for axis in range(3)]
                upper = [max(p[axis] for p in positions) for axis in range(3)]
                current = config["Visualization Manager"]["Views"]["Current"]
                current["Focal Point"] = {
                    axis: (lo + hi) / 2 for axis, lo, hi in zip("XYZ", lower, upper)
                }
                current["Distance"] = max(
                    20.0, 1.4 * math.hypot(upper[0] - lower[0], upper[1] - lower[1]) + 20.0
                )
            with tempfile.NamedTemporaryFile(mode="w", prefix="lamm-view-", suffix=".rviz",
                                             delete=False) as stream:
                yaml.safe_dump(config, stream, sort_keys=False)
                temporary_config = Path(stream.name)
            rviz_path = temporary_config

        worker = Node(package="btc_loop", executable="load_cloud_show", name="load_cloud_rgb",
                      output="screen", parameters=[parameters])
        rviz = Node(package="rviz2", executable="rviz2", name="rviz2",
                    arguments=["-d", str(rviz_path)],
                    condition=IfCondition(LaunchConfiguration("rviz")))

        def on_worker_exit(event, launch_context):
            if event.returncode and not launch_context.is_shutdown:
                raise RuntimeError(f"LAMM viewer exited with status {event.returncode}")
            return []

        def cleanup(launch_context):
            if temporary_config is not None:
                temporary_config.unlink(missing_ok=True)
            return []

        return [
            RegisterEventHandler(OnProcessExit(target_action=worker, on_exit=on_worker_exit)),
            RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=[
                EmitEvent(event=Shutdown(reason="LAMM RViz closed"))])),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            worker, rviz,
        ]

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("setting_path", default_value=str(share / "config" / "config_multi_mapping.yaml")),
        DeclareLaunchArgument("root_dir"),
        DeclareLaunchArgument("load_dir"),
        DeclareLaunchArgument("data_num", default_value="2"),
        DeclareLaunchArgument("is_rgb", default_value="false"),
        DeclareLaunchArgument("is_body", default_value="false"),
        DeclareLaunchArgument("display_voxel_size", default_value="0.0",
                              description="Per-scan voxel size for displayed/exported map; 0 disables it"),
        OpaqueFunction(function=start),
    ])
