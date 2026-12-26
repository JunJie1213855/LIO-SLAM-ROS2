import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('freedom')
    generated_pcd = os.path.join(pkg_share, 'generated_pcd') + os.sep

    declared_arguments = [
        # voxel_size = 0.2 for outdoor datasets and 0.1 for indoor datasets
        DeclareLaunchArgument('voxel_size', default_value='0.2'),
        DeclareLaunchArgument(
            'ground_truth_path',
            default_value=os.path.join(generated_pcd, 'ground_truth_voxel.pcd')),
        DeclareLaunchArgument(
            'static_map_path',
            default_value=os.path.join(generated_pcd, 'static_map_voxel.pcd')),
    ]

    node = Node(
        package='freedom',
        executable='static_map_evaluate',
        name='static_map_evaluate',
        output='screen',
        parameters=[{
            'voxel_size': LaunchConfiguration('voxel_size'),
            'ground_truth_path': LaunchConfiguration('ground_truth_path'),
            'static_map_path': LaunchConfiguration('static_map_path'),
        }],
    )

    return LaunchDescription(declared_arguments + [node])
