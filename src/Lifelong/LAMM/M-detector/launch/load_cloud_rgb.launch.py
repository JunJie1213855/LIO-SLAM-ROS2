from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory("m_detector"))
    def start(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)
        def directory(name):
            return str(Path(arg(name)).expanduser().resolve()) + "/"
        parameters = {}
        with open(arg("params_file"), encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        def flatten(values, prefix=""):
            for name, value in values.items():
                key = prefix + name
                if isinstance(value, dict):
                    yield from flatten(value, key + ".")
                elif value is not None:
                    yield key, value
        parameters.update(dict(flatten(config)))
        session = arg("session_dir")
        legacy = arg("load_dir")
        if bool(session) == bool(legacy):
            raise ValueError("Set exactly one of session_dir (RPGO Session) or load_dir (legacy)")
        common = {"data_num": 1, "m_num": 2, "setting_path": arg("setting_path"),
                  "is_rgb": arg("is_rgb").lower() == "true"}
        if session:
            if not arg("output_dir"):
                raise ValueError("session_dir requires a new output_dir outside the input Session")
            common.update(session_dir=directory("session_dir"),
                          output_dir=str(Path(arg("output_dir")).expanduser().resolve()), load_dir="")
        else:
            data = Path(directory("load_dir"))
            destination = Path(arg("output_dir")).expanduser().resolve() if arg("output_dir") else data
            common.update(load_dir=str(data) + "/", session_dir="",
                          dir_back=str(destination / "once_saved") + "/",
                          **{"dyn_obj.save_file": str(destination / "once_saved") + "/",
                             "steady_save": str(destination / "twice_saved") + "/"})
        parameters.update(common)
        return [Node(package="m_detector", executable="load_cloud_rgb", name="load_cloud_rgb",
                     output="screen", parameters=[parameters]),
                Node(package="rviz2", executable="rviz2", name="rviz2",
                     arguments=["-d", str(share / "rviz_cfg" / "ros2.rviz")],
                     condition=IfCondition(LaunchConfiguration("rviz")))]
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("setting_path", default_value=str(share / "config" / "config_multi_mapping.yaml")),
        DeclareLaunchArgument("load_dir", default_value="", description="Legacy pose.txt + pcd/ input"),
        DeclareLaunchArgument("session_dir", default_value="", description="RPGO Session: Scans, KITTI poses, seconds timestamps and session.yaml"),
        DeclareLaunchArgument("output_dir", default_value="", description="New output directory outside input Session"),
        DeclareLaunchArgument("is_rgb", default_value='false'),
        DeclareLaunchArgument("params_file", default_value=str(share / "config" / "load_config_avia.yaml")),
        OpaqueFunction(function=start),
    ])
