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
        DeclareLaunchArgument("pnoise", default_value="0.02"),
        DeclareLaunchArgument("file_path", default_value=FindPackageShare("balm2")),
        DeclareLaunchArgument("playback_rate", default_value="10.0"),
        DeclareLaunchArgument("interactive", default_value="false"),
        DeclareLaunchArgument("keep_alive", default_value="true"),
        Node(package="balm2", executable="consistency", name="consistency",
             output="screen", parameters=[{
                 "pnoise": ParameterValue(LaunchConfiguration("pnoise"), value_type=float),
                 "file_path": ParameterValue(LaunchConfiguration("file_path"), value_type=str),
                 "playback_rate": ParameterValue(LaunchConfiguration("playback_rate"), value_type=float),
                 "interactive": ParameterValue(LaunchConfiguration("interactive"), value_type=bool),
                 "keep_alive": ParameterValue(LaunchConfiguration("keep_alive"), value_type=bool),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("balm2"), "rviz_cfg", "back.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
