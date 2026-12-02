#!/usr/bin/env python3
"""Replay a short real UrbanNav segment through the installed SE3-LIO/RPGO launch."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from rpgo.msg import KeyFrame


def stamp(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', default='/home/ros/dataset/urbannav/2020-03-14-16-45-35')
    parser.add_argument('--seconds', type=float, default=20.0, help='Sensor-time span to check')
    parser.add_argument('--rate', type=float, default=0.5)
    parser.add_argument('--domain-id', type=int, default=176)
    parser.add_argument('--output-dir')
    args = parser.parse_args()
    if args.seconds <= 0 or args.rate <= 0:
        parser.error('--seconds and --rate must be positive')
    output = Path(args.output_dir or tempfile.mkdtemp(prefix='se3-rpgo-urbannav-')).resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_LOG_DIR'] = str(output / 'ros_logs')
    rclpy.init()
    node = rclpy.create_node('se3_rpgo_urbannav_smoke')
    odometry, clouds, keyframes, paths, local_maps, edges = {}, {}, [], [], [], set()
    node.create_subscription(Odometry, '/local/odometry', lambda m: odometry.update({stamp(m): m}), 100)
    node.create_subscription(PointCloud2, '/local/cloud_registered_body', lambda m: clouds.update({stamp(m): m}), 100)
    node.create_subscription(KeyFrame, '/lio_slam/keyframe', keyframes.append, 100)
    node.create_subscription(PointCloud2, '/local/map', local_maps.append, 2)
    node.create_subscription(RosPath, '/lio_slam/path', paths.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(TFMessage, '/tf',
        lambda m: edges.update((t.header.frame_id, t.child_frame_id) for t in m.transforms), 100)
    client = node.create_client(Trigger, '/lio_slam/save_optimized_map')
    processes = []
    logs = []

    def start(command, name):
        log = (output / name).open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def spin_until(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            for process, log in ((frontend, 'frontend.log'), (backend, 'backend.log')):
                if process.poll() is not None:
                    raise RuntimeError(f'Launch exited. See {output / log}')
            rclpy.spin_once(node, timeout_sec=0.05)
        assert predicate(), f'Timed out; logs: {output}'

    def stop(process):
        if process.poll() is None:
            # ros2 launch forwards SIGINT to its children. Signalling the whole
            # group here would deliver it twice and interrupt node destruction.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=40)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                raise RuntimeError('Process failed to stop gracefully')

    try:
        frontend_config = Path(get_package_share_directory('se3_lio')) / 'config'
        rpgo_config = Path(get_package_share_directory('rpgo')) / 'config'
        frontend = start(['ros2', 'launch', 'se3_lio', 'run.launch.py',
            f'config:={frontend_config / "urbannav.yaml"}', 'use_sim_time:=true', 'rviz:=false'],
            'frontend.log')
        backend = start(['ros2', 'launch', 'rpgo', 'rpgo.launch.py',
            f'backend_config:={rpgo_config / "slam.yaml"}',
            f'registration_config:={rpgo_config / "loop_outdoor_gicp.yaml"}',
            f'adapter_config:={rpgo_config / "se3_lio.yaml"}',
            'descriptor:=solid', 'use_sim_time:=true', 'rviz:=false',
            f'save_map_path:={output / "optimized_map.pcd"}'], 'backend.log')
        spin_until(lambda: client.service_is_ready() and
            node.count_publishers('/local/odometry') > 0 and
            node.count_subscribers('/local/cloud_registered_body') >= 2, 30)
        player = start(['ros2', 'bag', 'play', args.bag, '--clock', '--rate', str(args.rate),
            '--topics', '/velodyne_points', '/imu/data'], 'play.log')
        spin_until(lambda: len(odometry) >= 2 and
            (max(odometry) - min(odometry)) * 1e-9 >= args.seconds,
            45 + 3 * args.seconds / args.rate)
        stop(player)
        # Let already received frontend and backend messages drain.
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(clouds) >= 10 and len(keyframes) >= 2 and paths
        assert any(m.width > 0 and m.header.frame_id == 'world' and stamp(m) in odometry
                   for m in local_maps), 'Missing frontend map in odometry frame'
        for ns, cloud in clouds.items():
            assert ns in odometry, 'Deskewed cloud has no exactly matching odometry'
            odom = odometry[ns]
            assert cloud.header.frame_id == odom.child_frame_id == 'base_link'
            assert odom.header.frame_id == 'world'
            p, q = odom.pose.pose.position, odom.pose.pose.orientation
            assert all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            assert abs(sum(v*v for v in (q.x, q.y, q.z, q.w)) - 1) < 1e-5
        for frame in keyframes:
            assert stamp(frame) in clouds and stamp(frame.cloud) == stamp(frame)
            assert frame.header.frame_id == 'world' and frame.cloud.header.frame_id == 'base_link'
            expected = odometry[stamp(frame)].pose.pose
            actual = frame.odom_pose
            assert all(abs(getattr(actual.position, axis) - getattr(expected.position, axis)) < 1e-8
                       for axis in ('x', 'y', 'z'))
            # Quaternion signs may change during matrix conversion.
            dot = sum(getattr(actual.orientation, axis) * getattr(expected.orientation, axis)
                      for axis in ('x', 'y', 'z', 'w'))
            assert abs(abs(dot) - 1) < 1e-8
        assert paths[-1].header.frame_id == 'map' and len(paths[-1].poses) >= 2
        assert {('map', 'world'), ('world', 'base_link')} <= edges
        assert ('map', 'base_link') not in edges, 'Conflicting frontend TF'
        future = client.call_async(Trigger.Request())
        spin_until(future.done, 30)
        response = future.result()
        assert response.success, response.message
        pcd = output / 'optimized_map.pcd'
        assert pcd.stat().st_size > 1000
        print(f'PASS: {len(odometry)} poses, {len(clouds)} deskewed scans, '
              f'{len(keyframes)} RPGO keyframes; exact timestamps, body coordinates, TF local map and PCD save')
        print(f'Results and logs: {output}')
    finally:
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
