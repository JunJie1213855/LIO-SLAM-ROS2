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
        DeclareLaunchArgument("total_layer_num", default_value="3"),
        DeclareLaunchArgument("pcd_name_fill_num", default_value="0"),
        DeclareLaunchArgument("thread_num", default_value="16"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="hba", executable="hba", name="hba",
             output="screen", parameters=[{
                 "data_path": ParameterValue(LaunchConfiguration("data_path"), value_type=str),
                 "total_layer_num": ParameterValue(LaunchConfiguration("total_layer_num"), value_type=int),
                 "pcd_name_fill_num": ParameterValue(LaunchConfiguration("pcd_name_fill_num"), value_type=int),
                 "thread_num": ParameterValue(LaunchConfiguration("thread_num"), value_type=int),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("hba"), "rviz_cfg", "hba.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
