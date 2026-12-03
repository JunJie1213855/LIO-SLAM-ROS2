from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities.to_parameters_list import is_node_name_matched
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
import os
from pathlib import Path
import yaml


def parameter_blocks(document, scope=""):
    for name, value in document.items():
        if name == "ros__parameters":
            yield scope, value
        elif isinstance(value, dict):
            yield from parameter_blocks(value, f"{scope}/{name.strip('/')}")


def generate_launch_description():
    # set path to config file
    config_file_path = os.path.join(
        get_package_share_directory("se3_lio"),
        "config",
        "examples.yaml",
    )

    # set path to rviz config file
    rviz_file_path = os.path.join(
        get_package_share_directory("se3_lio"),
        "rviz",
        "rviz.rviz",
    )

    rviz = LaunchConfiguration("rviz", default="false")
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    def start_rviz(context):
        config = Path(LaunchConfiguration("config").perform(context))
        namespace = context.launch_configurations.get("ros_namespace", "").strip("/")
        node_name = f"/{namespace}/lio_node" if namespace else "/lio_node"
        odom_frame = "map"
        # ROS applies matching parameter sections in file order.
        for scope, parameters in parameter_blocks(yaml.safe_load(config.read_text()) or {}):
            if is_node_name_matched(scope, node_name):
                odom_frame = parameters.get("odom_frame_id", odom_frame)
        return [Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_file_path, "-f", odom_frame],
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        )]

    # Create Node
    node = Node(
        package="se3_lio",
        executable="lio_node",
        name="lio_node",
        parameters=[LaunchConfiguration("config"), {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=config_file_path,
                                  description="Absolute path to ROS 2 parameter YAML"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock time (set true when replaying a rosbag with --clock)",
            ),
            node,
            OpaqueFunction(function=start_rviz, condition=IfCondition(rviz)),
        ]
    )
