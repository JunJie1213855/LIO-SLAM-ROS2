from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('uni_ba'), 'config', 'balm.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('session_dir'),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('graph_file', default_value=''),
        Node(package='uni_ba', executable='uni_ba', name='uni_ba', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 name: ParameterValue(LaunchConfiguration(name), value_type=str)
                 for name in ['session_dir', 'output_dir', 'graph_file']
             }]),
    ])
