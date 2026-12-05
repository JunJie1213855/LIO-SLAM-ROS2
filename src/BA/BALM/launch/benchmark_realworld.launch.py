from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("voxel_size", default_value="2.0"),
        DeclareLaunchArgument("file_path", default_value=FindPackageShare("balm2")),
        DeclareLaunchArgument("session_dir", default_value="", description="RPGO Session or parent run directory"),
        DeclareLaunchArgument("output_dir", default_value="", description="New output directory for Session input"),
        DeclareLaunchArgument("save_map", default_value="true", description="Export full XYZI map for Session input"),
        DeclareLaunchArgument("output_poses", default_value=""),
        DeclareLaunchArgument("interactive", default_value="false"),
        DeclareLaunchArgument("keep_alive", default_value="true"),
        Node(package="balm2", executable="benchmark_realworld", name="benchmark_realworld",
             output="screen", parameters=[{
                 "voxel_size": ParameterValue(LaunchConfiguration("voxel_size"), value_type=float),
                 "file_path": ParameterValue(LaunchConfiguration("file_path"), value_type=str),
                 "session_dir": ParameterValue(LaunchConfiguration("session_dir"), value_type=str),
                 "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str),
                 "save_map": ParameterValue(LaunchConfiguration("save_map"), value_type=bool),
                 "output_poses": ParameterValue(LaunchConfiguration("output_poses"), value_type=str),
                 "interactive": ParameterValue(LaunchConfiguration("interactive"), value_type=bool),
                 "keep_alive": ParameterValue(LaunchConfiguration("keep_alive"), value_type=bool),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("balm2"), "rviz_cfg", "back.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
