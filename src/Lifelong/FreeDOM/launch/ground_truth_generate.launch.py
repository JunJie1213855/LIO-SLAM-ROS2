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
        DeclareLaunchArgument('sensor_tf_frame', default_value='velodyne'),
        DeclareLaunchArgument('map_tf_frame', default_value='map'),
        DeclareLaunchArgument('pointcloud_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument('save_map_topic', default_value='/save_map'),
        # voxel_size = 0.2 for outdoor datasets and 0.1 for indoor datasets
        DeclareLaunchArgument('voxel_size', default_value='0.2'),
        # min_range = 2.7 for outdoor datasets and 0.0 for indoor datasets
        DeclareLaunchArgument('min_range', default_value='2.7'),
        DeclareLaunchArgument('max_range', default_value='1000.0'),
        DeclareLaunchArgument('save_map_path', default_value=generated_pcd),
        DeclareLaunchArgument('enable_save_frame', default_value='false'),
        DeclareLaunchArgument(
            'save_frame_path',
            default_value=os.path.join(generated_pcd, 'frame') + os.sep),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    node = Node(
        package='freedom',
        executable='ground_truth_generate',
        name='ground_truth_generate',
        output='screen',
        parameters=[{
            'sensor_tf_frame': LaunchConfiguration('sensor_tf_frame'),
            'map_tf_frame': LaunchConfiguration('map_tf_frame'),
            'pointcloud_topic': LaunchConfiguration('pointcloud_topic'),
            'save_map_topic': LaunchConfiguration('save_map_topic'),
            'voxel_size': LaunchConfiguration('voxel_size'),
            'min_range': LaunchConfiguration('min_range'),
            'max_range': LaunchConfiguration('max_range'),
            'save_map_path': LaunchConfiguration('save_map_path'),
            'enable_save_frame': LaunchConfiguration('enable_save_frame'),
            'save_frame_path': LaunchConfiguration('save_frame_path'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(declared_arguments + [node])
