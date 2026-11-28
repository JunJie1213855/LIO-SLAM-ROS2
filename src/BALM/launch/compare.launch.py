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
        DeclareLaunchArgument("method", default_value="PA_test",
                              choices=["PA_test", "BAREG_test", "BALM1_test", "EF_test"]),
        DeclareLaunchArgument("winSize", default_value="10"),
        DeclareLaunchArgument("sufSize", default_value="20"),
        DeclareLaunchArgument("ptsSize", default_value="40"),
        DeclareLaunchArgument("point_noise", default_value="0.01"),
        DeclareLaunchArgument("surf_range", default_value="2.0"),
        DeclareLaunchArgument("tseed", default_value="2"),
        DeclareLaunchArgument("interactive", default_value="false"),
        DeclareLaunchArgument("keep_alive", default_value="true"),
        Node(package="balm2", executable=LaunchConfiguration("method"), name=LaunchConfiguration("method"),
             output="screen", parameters=[{
                 "winSize": ParameterValue(LaunchConfiguration("winSize"), value_type=int),
                 "sufSize": ParameterValue(LaunchConfiguration("sufSize"), value_type=int),
                 "ptsSize": ParameterValue(LaunchConfiguration("ptsSize"), value_type=int),
                 "point_noise": ParameterValue(LaunchConfiguration("point_noise"), value_type=float),
                 "surf_range": ParameterValue(LaunchConfiguration("surf_range"), value_type=float),
                 "tseed": ParameterValue(LaunchConfiguration("tseed"), value_type=int),
                 "interactive": ParameterValue(LaunchConfiguration("interactive"), value_type=bool),
                 "keep_alive": ParameterValue(LaunchConfiguration("keep_alive"), value_type=bool),
             }]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([
                 FindPackageShare("balm2"), "rviz_cfg", "back.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
