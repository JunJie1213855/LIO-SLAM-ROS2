from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = ParameterValue(LaunchConfiguration('config'), value_type=str)
    rviz_enabled = IfCondition(LaunchConfiguration('rviz'))
    worker = Node(package='elite', executable='elite_node', name='elite_run',
                  parameters=[{'config': config}], output='screen')
    publisher = Node(package='elite', executable='elite_node', name='elite',
                     parameters=[{'config': config, 'publish_only': True}], output='screen')
    rviz = Node(package='rviz2', executable='rviz2', output='screen', arguments=[
        '-d', PathJoinSubstitution([FindPackageShare('elite'), 'rviz', 'elite.rviz'])])

    def on_result(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f'ELite exited with status {event.returncode}')
        return [publisher, rviz] if rviz_enabled.evaluate(context) else []

    def on_publisher_exit(event, context):
        if event.returncode and not context.is_shutdown:
            raise RuntimeError(f'ELite result publisher exited with status {event.returncode}')
        return []

    return LaunchDescription([
        DeclareLaunchArgument('config', description='ELite session configuration YAML'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        RegisterEventHandler(OnProcessExit(target_action=worker, on_exit=on_result)),
        RegisterEventHandler(OnProcessExit(target_action=publisher, on_exit=on_publisher_exit)),
        RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=[
            EmitEvent(event=Shutdown(reason='ELite RViz closed'))])),
        worker,
    ])
