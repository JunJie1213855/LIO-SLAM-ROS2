from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("data_path", default_value=""),
        DeclareLaunchArgument("session_dir", default_value="", description="RPGO Session or parent run directory"),
        DeclareLaunchArgument("output_dir", default_value="", description="New output directory for Session input"),
        DeclareLaunchArgument("save_map", default_value="true", description="Export full XYZI map for Session input"),
        DeclareLaunchArgument("total_layer_num", default_value="3"),
        DeclareLaunchArgument("pcd_name_fill_num", default_value="0"),
        DeclareLaunchArgument("thread_num", default_value="16"),
        DeclareLaunchArgument("downsample_size", default_value="0.1"),
        DeclareLaunchArgument("global_downsample_size", default_value="0.1"),
        DeclareLaunchArgument("merged_downsample_size", default_value="0.05"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="hba", executable="hba", name="hba",
             output="screen", parameters=[{
                 "data_path": ParameterValue(LaunchConfiguration("data_path"), value_type=str),
                 "session_dir": ParameterValue(LaunchConfiguration("session_dir"), value_type=str),
                 "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str),
                 "save_map": ParameterValue(LaunchConfiguration("save_map"), value_type=bool),
                 "total_layer_num": ParameterValue(LaunchConfiguration("total_layer_num"), value_type=int),
                 "pcd_name_fill_num": ParameterValue(LaunchConfiguration("pcd_name_fill_num"), value_type=int),
                 "thread_num": ParameterValue(LaunchConfiguration("thread_num"), value_type=int),
                 "downsample_size": ParameterValue(LaunchConfiguration("downsample_size"), value_type=float),
                 "global_downsample_size": ParameterValue(LaunchConfiguration("global_downsample_size"), value_type=float),
                 "merged_downsample_size": ParameterValue(LaunchConfiguration("merged_downsample_size"), value_type=float),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("hba"), "rviz_cfg", "hba.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
