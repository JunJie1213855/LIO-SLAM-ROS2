from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("file_path", default_value=""),
        DeclareLaunchArgument("THR_NUM", default_value="8"),
        Node(package="hba", executable="calculate_MME", name="calculate_MME",
             output="screen", parameters=[{
                 "file_path": ParameterValue(LaunchConfiguration("file_path"), value_type=str),
                 "THR_NUM": ParameterValue(LaunchConfiguration("THR_NUM"), value_type=int),
             }]),
    ])
