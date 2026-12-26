import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('freedom')

    declared_arguments = [
        DeclareLaunchArgument(
            'config',
            default_value=os.path.join(pkg_share, 'config', 'indoor_stairs.yaml'),
            description='FreeDOM parameter file.'),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/velodyne_points',
            description='Input sensor_msgs/PointCloud2 topic.'),
        DeclareLaunchArgument(
            'map_tf_frame',
            default_value='map',
            description='Fixed map frame.'),
        DeclareLaunchArgument(
            'sensor_tf_frame',
            default_value='velodyne',
            description='LiDAR frame in the input point cloud.'),
        DeclareLaunchArgument(
            'save_map_topic',
            default_value='/save_map',
            description='std_msgs/Empty topic that triggers map saving.'),
        DeclareLaunchArgument(
            'save_map_path',
            default_value=os.path.join(pkg_share, 'generated_pcd') + os.sep,
            description='Directory for saved static maps; must end with a path separator.'),
        DeclareLaunchArgument(
            'fov_mask_path',
            default_value=os.path.join(pkg_share, 'config') + os.sep,
            description='Directory containing the FOV mask file.'),
        DeclareLaunchArgument(
            'learn_fov',
            default_value='false',
            description='Learn the LiDAR FOV mask.'),
        DeclareLaunchArgument(
            'enable_visualization',
            default_value='true',
            description='Publish intermediate visualization results.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the bag /clock time source.'),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2.'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(pkg_share, 'config', 'rviz_indoor.rviz'),
            description='RViz2 configuration file.'),
    ]

    freedom_node = Node(
        package='freedom',
        executable='freedom_node',
        name='freedom',
        output='screen',
        parameters=[
            LaunchConfiguration('config'),
            {
                'pointcloud_topic': LaunchConfiguration('pointcloud_topic'),
                'map_tf_frame': LaunchConfiguration('map_tf_frame'),
                'sensor_tf_frame': LaunchConfiguration('sensor_tf_frame'),
                'save_map_topic': LaunchConfiguration('save_map_topic'),
                'save_map_path': LaunchConfiguration('save_map_path'),
                'fov_mask_path': LaunchConfiguration('fov_mask_path'),
                'learn_fov': LaunchConfiguration('learn_fov'),
                'enable_visualization': LaunchConfiguration('enable_visualization'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', LaunchConfiguration('rviz_config'),
            '-f', LaunchConfiguration('map_tf_frame'),
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(declared_arguments + [freedom_node, rviz_node])
