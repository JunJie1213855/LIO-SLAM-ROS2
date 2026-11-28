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
        DeclareLaunchArgument("file_path", default_value=""),
        DeclareLaunchArgument("downsample_size", default_value="0.1"),
        DeclareLaunchArgument("pcd_name_fill_num", default_value="0"),
        DeclareLaunchArgument("marker_size", default_value="0.5"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="hba", executable="visualize_map", name="visualize_map",
             output="screen", parameters=[{
                 "file_path": ParameterValue(LaunchConfiguration("file_path"), value_type=str),
                 "downsample_size": ParameterValue(LaunchConfiguration("downsample_size"), value_type=float),
                 "pcd_name_fill_num": ParameterValue(LaunchConfiguration("pcd_name_fill_num"), value_type=int),
                 "marker_size": ParameterValue(LaunchConfiguration("marker_size"), value_type=float),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("hba"), "rviz_cfg", "hba.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
