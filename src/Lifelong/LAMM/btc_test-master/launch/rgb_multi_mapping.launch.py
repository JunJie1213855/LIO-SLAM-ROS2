from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory("btc_loop"))
    def start(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)
        def directory(name):
            return str(Path(arg(name)).expanduser().resolve()) + "/"
        parameters = {
            "root_dir": directory("root_dir"), "data_num": int(arg("data_num")),
            "setting_path": arg("setting_path"), "icp_threshold": float(arg("icp_threshold")),
            "is_body": arg("is_body").lower() == "true",
            "dist_threshold": 1.5, "mean_threshold": 15.0, "dist_threshold_multi": 15.0,
            "loopNoiseScore": 0.1, "odomNoiseScore": 1e-6, "if_debug": False,
            "frame_num_threshold": 50, "if_self": True, "calc_gt_enable": False,
            "data_name": "1",
        }
        return [Node(package="btc_loop", executable="rgb_multi_mapping", name="rgb_multi_mapping",
                     output="screen", parameters=[parameters]),
                Node(package="rviz2", executable="rviz2", name="rviz2",
                     arguments=["-d", str(share / "rviz_cfg" / "ros2.rviz")],
                     condition=IfCondition(LaunchConfiguration("rviz")))]
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("setting_path", default_value=str(share / "config" / "config_velo_kitti_fine.yaml")),
        DeclareLaunchArgument("root_dir"),
        DeclareLaunchArgument("data_num", default_value='2'),
        DeclareLaunchArgument("is_body", default_value='false',
                              description="Input scans are in the local LiDAR/body frame"),
        DeclareLaunchArgument("icp_threshold", default_value='0.3'),
        OpaqueFunction(function=start),
    ])
