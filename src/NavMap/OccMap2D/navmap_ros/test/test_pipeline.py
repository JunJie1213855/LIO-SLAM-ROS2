"""Exercise actual ROS processes, pose synchronization and historical map replacement."""
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from mapconversion_msgs.msg import HeightMap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
import yaml


def spin_until(node, predicate, timeout=12):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        node.executor.spin_once(timeout_sec=0.05)
        if predicate():
            return
    raise AssertionError('ROS condition timed out')


def odometry(second, x):
    msg = Odometry()
    msg.header.frame_id = 'world'
    msg.child_frame_id = 'imu'
    msg.header.stamp = Time(sec=second)
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.z = 1.0
    msg.pose.pose.orientation.w = 1.0
    return msg


def cloud(second, x, slope=0.0):
    # Floor below a moving sensor; endpoints are already in world.
    points = [(x + i * 0.15, j * 0.15, slope * i * 0.15)
              for i in range(-12, 13) for j in range(-12, 13)]
    msg = PointCloud2()
    msg.header.stamp = Time(sec=second)
    msg.header.frame_id = 'world'
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z'))]
    msg.point_step, msg.row_step = 12, 12 * len(points)
    msg.is_dense = True
    msg.data = b''.join(struct.pack('<fff', *p) for p in points)
    return msg


def path(entries):
    result = RosPath()
    result.header.frame_id = 'map'
    for second, x in entries:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = Time(sec=second)
        p.pose.position.x, p.pose.position.z = float(x), 1.0
        p.pose.orientation.w = 1.0
        result.poses.append(p)
    result.header.stamp = result.poses[-1].header.stamp
    return result


def known_x_bounds(grid):
    # OccMap2D can keep unknown padding between x=0 and a positive map extent.
    xs = [grid.info.origin.position.x + (i % grid.info.width + 0.5) * grid.info.resolution
          for i, value in enumerate(grid.data) if value != -1]
    assert xs
    return min(xs), max(xs)


def run_pipeline(tmp_path, source, slope=0.0):
    frame = 'world' if source == 'odometry' else 'map'
    prefix = f'/navmap_test_{os.getpid()}_{source}'
    params = {
        'navmap_octomap': {'ros__parameters': {
            'pose_source': source, 'map_frame': frame, 'resolution': 0.2,
            'min_range': 0.0, 'publish_rate_hz': 10.0, 'sync_tolerance_s': 2.0,
            'body_from_sensor': [0.4, 0.0, 0.0, 0.0, 0.0, 0.0],
            'cloud_topic': prefix + '/cloud', 'odom_topic': prefix + '/odom',
            'optimized_path_topic': prefix + '/path', 'octomap_topic': prefix + '/octomap'}},
        'map_conversion': {'ros__parameters': {
            'map_frame': frame, 'minimum_z': 0.2, 'max_slope_ugv': 0.01 if slope else 0.3,
            'partial_map_updates': False, 'subscriber_qos_transient_local': True,
            'publisher_qos_transient_local': True}},
    }
    config = tmp_path / 'params.yaml'
    config.write_text(yaml.safe_dump(params))
    logs, processes = [], []
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('navmap_pipeline_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        for pkg, exe, remaps in [
            ('navmap_ros', 'navmap_octomap_node', []),
            ('navmap_ros', 'map_conversion_oct_node', [
                '-r', '/octomap:=' + prefix + '/octomap',
                '-r', '/mapUGV:=' + prefix + '/map',
                '-r', '/mapUAV:=' + prefix + '/map_uav']),
        ]:
            logfile = (tmp_path / (exe + '.log')).open('w+')
            logs.append(logfile)
            binary = Path(get_package_prefix(pkg)) / 'lib' / pkg / exe
            processes.append(subprocess.Popen(
                [str(binary), '--ros-args', '--params-file', str(config), *remaps],
                stdout=logfile, stderr=subprocess.STDOUT))
        odom_pub = node.create_publisher(Odometry, prefix + '/odom', 10)
        cloud_pub = node.create_publisher(PointCloud2, prefix + '/cloud', 10)
        path_pub = node.create_publisher(RosPath, prefix + '/path',
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        maps, uav_maps = [], []
        node.create_subscription(OccupancyGrid, prefix + '/map', maps.append,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(OccupancyGrid, prefix + '/map_uav', uav_maps.append,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        spin_until(node, lambda: odom_pub.get_subscription_count() > 0 and
                   cloud_pub.get_subscription_count() > 0 and
                   (source == 'odometry' or path_pub.get_subscription_count() > 0))

        # A cloud between two odometry samples must use the interpolated pose.
        odom_pub.publish(odometry(10, 10))
        odom_pub.publish(odometry(12, 12))
        cloud_pub.publish(cloud(11, 11, slope))
        if source == 'optimized_path':
            path_pub.publish(path([(11, 11)]))
        spin_until(node, lambda: bool(maps) and bool(uav_maps))
        initial = maps[-1]
        aerial = uav_maps[-1]
        assert aerial.header == initial.header
        assert aerial.info == initial.info
        assert all(ground == air or ground == 100
                   for ground, air in zip(initial.data, aerial.data))
        if slope:
            assert any(ground == 100 and air == 0
                       for ground, air in zip(initial.data, aerial.data))
        assert initial.header.frame_id == frame
        assert initial.header.stamp.sec == 11  # sensor time, not wall/bag clock
        assert initial.info.width > 0 and initial.info.height > 0
        assert 0 in initial.data  # real free voxels generated by ray casting
        # The sensor is near x=11; casting from the world origin would extend
        # the grid back to x=0 and fail this bound.
        initial_bounds = known_x_bounds(initial)
        assert initial_bounds[0] > 8.0

        if source == 'optimized_path':
            path_pub.publish(path([(11, 31)]))
            spin_until(node, lambda: known_x_bounds(maps[-1])[0] > 28.0)
            corrected = maps[-1]
            corrected_bounds = known_x_bounds(corrected)
            assert abs((corrected_bounds[1] - corrected_bounds[0]) -
                       (initial_bounds[1] - initial_bounds[0])) < 0.5
            assert corrected_bounds[0] > initial_bounds[0] + 19.0

            # An unknown keyframe must not silently create a partial map.
            count = len(maps)
            path_pub.publish(path([(11, 31), (12, 32)]))
            until = time.monotonic() + 0.5
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=0.05)
            assert len(maps) == count
            cloud_pub.publish(cloud(12, 12))
            spin_until(node, lambda: maps[-1].header.stamp.sec == 12)
            assert known_x_bounds(maps[-1])[0] > 28.0

        assert all(p.poll() is None for p in processes)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.seek(0)
            print(log.read())
            log.close()


class PipelineTest(unittest.TestCase):
    def test_odometry(self):
        with tempfile.TemporaryDirectory(prefix='navmap_lio_test_') as directory:
            run_pipeline(Path(directory), 'odometry')

    def test_optimized_path(self):
        with tempfile.TemporaryDirectory(prefix='navmap_rpgo_test_') as directory:
            run_pipeline(Path(directory), 'optimized_path')

    def test_ugv_slope_constraint_does_not_block_uav(self):
        with tempfile.TemporaryDirectory(prefix='navmap_dual_map_test_') as directory:
            run_pipeline(Path(directory), 'odometry', slope=0.2)

    def test_path_converter_preserves_height_map_interface(self):
        prefix = f'/navmap_path_test_{os.getpid()}'
        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node('navmap_path_test', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        binary = Path(get_package_prefix('navmap_ros')) / 'lib/navmap_ros/path_converter_node'
        with tempfile.TemporaryFile(mode='w+') as log:
            process = subprocess.Popen([
                str(binary), '--ros-args', '-p', 'path_offset:=0.3',
                '-p', 'path_smothing_length:=1',
                '-r', 'heightMap:=' + prefix + '/height',
                '-r', 'pathIn:=' + prefix + '/plan',
                '-r', 'pathOut:=' + prefix + '/plan_3d'],
                stdout=log, stderr=subprocess.STDOUT)
            try:
                height_pub = node.create_publisher(HeightMap, prefix + '/height', 10)
                path_pub = node.create_publisher(RosPath, prefix + '/plan', 10)
                paths = []
                node.create_subscription(RosPath, prefix + '/plan_3d', paths.append, 10)
                spin_until(node, lambda: height_pub.get_subscription_count() > 0 and
                           path_pub.get_subscription_count() > 0)
                height = HeightMap()
                height.header.frame_id = 'map'
                height.info.resolution = 1.0
                height.info.width = height.info.height = 3
                height.info.origin.orientation.w = 1.0
                height.bottom = [0.25] * 9
                height.top = [2.0] * 9
                plan = RosPath()
                plan.header.frame_id = 'map'
                plan.header.stamp = Time(sec=10)
                for x in (0.5, 1.5):
                    p = PoseStamped()
                    p.header = plan.header
                    p.pose.position.x = x
                    p.pose.position.y = 0.5
                    p.pose.orientation.w = 1.0
                    plan.poses.append(p)
                height_pub.publish(height)
                path_pub.publish(plan)
                spin_until(node, lambda: any(len(p.poses) == 2 for p in paths))
                lifted = next(p for p in reversed(paths) if len(p.poses) == 2)
                self.assertEqual(lifted.header, plan.header)
                for p in lifted.poses:
                    self.assertAlmostEqual(p.pose.position.z, 0.55)
                self.assertIsNone(process.poll())
            finally:
                executor.shutdown()
                node.destroy_node()
                context.shutdown()
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                log.seek(0)
                print(log.read())


if __name__ == '__main__':
    unittest.main(verbosity=2)
