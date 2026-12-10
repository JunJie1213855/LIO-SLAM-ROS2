#!/usr/bin/env python3
"""Stream raw NCLT Velodyne packets + MS25 IMU to SE(3)-LIO, without a bag.

Unlike velodyne_sync, velodyne_hits.bin has not been motion-compensated using
the dataset odometry. Each packet keeps its real UTIME; its returns share that
time (the packet spans at most 552.96 us). No azimuth timing is invented.
Both sensor frames are rotated by diag(1,-1,-1) to z-up coordinates. Use the
matching ros/ros2/config/nclt.yaml, not the existing sync-only publisher profile.
Source format and calibration: https://robots.engin.umich.edu/nclt/nclt.pdf,
Table 4, Table 8, Table 9 and Section 7.3.
"""
import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import time

import numpy as np
import rclpy
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.duration import Duration
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField


HEADER = struct.Struct('<4HIQI')
MAGIC = (44444,) * 4
RAW_DTYPE = np.dtype([('x', '<u2'), ('y', '<u2'), ('z', '<u2'),
                      ('intensity', 'u1'), ('ring', 'u1')])
POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                        ('intensity', '<f4'), ('ring', '<u2'),
                        ('padding', '<u2'), ('time', '<f4')])


def ros_stamp(utime):
    from builtin_interfaces.msg import Time
    seconds, micros = divmod(int(utime), 1_000_000)
    return Time(sec=seconds, nanosec=micros * 1000)


def raw_packets(path, start_offset=0.0):
    """Yield actual packet UTIME and unmodified raw returns, checking headers."""
    with Path(path).open('rb') as stream:
        origin, previous = None, None
        while True:
            header = stream.read(HEADER.size)
            if not header:
                return
            if len(header) != HEADER.size:
                raise ValueError(f'Truncated packet header: {path}')
            *magic, count, utime, _padding = HEADER.unpack(header)
            if tuple(magic) != MAGIC or count > 384:
                raise ValueError(f'Invalid NCLT packet header at byte {stream.tell() - HEADER.size}')
            if previous is not None and utime < previous:
                raise ValueError('NCLT packet timestamps decreased')
            previous = utime
            if origin is None:
                origin = utime
            if utime < origin + round(start_offset * 1e6):
                stream.seek(count * RAW_DTYPE.itemsize, 1)
                continue
            payload = stream.read(count * RAW_DTYPE.itemsize)
            if len(payload) != count * RAW_DTYPE.itemsize:
                raise ValueError(f'Truncated packet data: {path}')
            yield utime, np.frombuffer(payload, dtype=RAW_DTYPE)


@dataclass
class Scan:
    start_us: int
    end_us: int
    points: np.ndarray


def raw_scans(path, scan_period=0.1, start_offset=0.0, max_frames=0):
    """Group consecutive packets into at most scan_period seconds per scan."""
    period_us = round(scan_period * 1e6)
    start, end, blocks, count = None, None, [], 0
    for utime, raw in raw_packets(path, start_offset):
        if start is not None and utime - start >= period_us:
            if blocks:
                yield Scan(start, end, np.concatenate(blocks))
                count += 1
                if max_frames and count >= max_frames:
                    return
            start, blocks = None, []
        if start is None:
            start = utime
        end = utime
        points = np.zeros(len(raw), dtype=POINT_DTYPE)
        for axis, sign in [('x', 1), ('y', -1), ('z', -1)]:
            points[axis] = sign * (raw[axis].astype(np.float64) * 0.005 - 100.0)
        points['intensity'], points['ring'] = raw['intensity'], raw['ring']
        points['time'] = (utime - start) * 1e-6
        if len(points):
            blocks.append(points)
    if blocks:
        yield Scan(start, end, np.concatenate(blocks))


def imu_samples(path, start_us, value_count=9):
    with Path(path).open() as stream:
        previous = None
        for row in csv.reader(stream):
            utime = int(row[0])
            if utime < start_us:
                continue
            values = np.asarray(row[1:], dtype=float)
            if len(values) != value_count or not np.isfinite(values).all():
                continue
            if previous is not None and utime <= previous:
                continue
            previous = utime
            yield utime, values


def cloud_message(scan):
    message = PointCloud2()
    message.header.stamp = ros_stamp(scan.start_us)
    message.header.frame_id = 'nclt_lidar'
    message.height, message.width = 1, len(scan.points)
    message.fields = [PointField(name=name, offset=POINT_DTYPE.fields[name][1],
        datatype=PointField.UINT16 if name == 'ring' else PointField.FLOAT32, count=1)
        for name in ['x', 'y', 'z', 'intensity', 'ring', 'time']]
    message.point_step = POINT_DTYPE.itemsize
    message.row_step = message.width * message.point_step
    message.is_dense = True
    message.data = scan.points.tobytes()
    return message


def imu_message(utime, values, euler=None):
    message = Imu()
    message.header.stamp = ros_stamp(utime)
    message.header.frame_id = 'nclt_imu'
    # Table 8: magnetometer[3], acceleration m/s^2 [3], angular rate rad/s [3].
    # This publisher uses x,-y,-z for BOTH sensors; it does not swap IMU x/y.
    (message.linear_acceleration.x, message.linear_acceleration.y,
     message.linear_acceleration.z) = map(float, values[3:6] * [1, -1, -1])
    (message.angular_velocity.x, message.angular_velocity.y,
     message.angular_velocity.z) = map(float, values[6:9] * [1, -1, -1])
    message.orientation_covariance[0] = -1.0
    if euler is not None:
        roll, pitch, yaw = euler / 2.0
        cr, cp, cy = np.cos([roll, pitch, yaw])
        sr, sp, sy = np.sin([roll, pitch, yaw])
        # ZYX angles in the original IMU convention. Changing both bases by
        # diag(1,-1,-1) keeps the rotation scalar and flips quaternion y/z.
        message.orientation.x = float(sr * cp * cy - cr * sp * sy)
        message.orientation.y = -float(cr * sp * cy + sr * cp * sy)
        message.orientation.z = -float(cr * cp * sy - sr * sp * cy)
        message.orientation.w = float(cr * cp * cy + sr * sp * sy)
        message.orientation_covariance[0] = 0.0
    return message


def sensor_events(scans, imu_path):
    first = next(scans, None)
    if first is None:
        return
    imu = iter(imu_samples(imu_path, first.start_us - 1_000_000))
    next_imu = next(imu, None)
    scan = first
    while True:
        while next_imu is not None and next_imu[0] <= scan.end_us:
            yield next_imu[0], 'imu', next_imu[1]
            next_imu = next(imu, None)
        # Deliver a scan only once all of its packet measurements were acquired.
        yield scan.end_us, 'cloud', scan
        last_end = scan.end_us
        scan = next(scans, None)
        if scan is None:
            break
    # Supply an upper IMU bracket to release the final frontend measurement.
    while next_imu is not None and next_imu[0] <= last_end + 100_000:
        yield next_imu[0], 'imu', next_imu[1]
        next_imu = next(imu, None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--date', required=True)
    parser.add_argument('--dataset-root', type=Path, default=Path('/home/ros/dataset/NCLT'))
    parser.add_argument('--rate', type=float, default=0.5)
    parser.add_argument('--scan-period', type=float, default=0.1)
    parser.add_argument('--start-offset', type=float, default=0.0,
                        help='Start this many data seconds after the first LiDAR packet')
    parser.add_argument('--imu-orientation', action='store_true',
                        help='Attach MS25 Euler attitude for Super-LIO dynamic initialization')
    parser.add_argument('--max-frames', type=int, default=0, help='0 publishes the full sequence')
    parser.add_argument('--startup-delay', type=float, default=3.0)
    args, ros_args = parser.parse_known_args()
    if (not all(math.isfinite(v) for v in [args.rate, args.scan_period, args.start_offset, args.startup_delay])
            or args.rate <= 0 or not 0 < args.scan_period <= 0.1 or args.start_offset < 0
            or args.max_frames < 0 or args.startup_delay < 0):
        parser.error('rate > 0, 0 < scan-period <= 0.1; offsets, delay and max-frames must be nonnegative')
    raw = args.dataset_root / f'{args.date}_vel' / args.date / 'velodyne_hits.bin'
    imu = args.dataset_root / f'{args.date}_sen' / args.date / 'ms25.csv'
    euler = imu.with_name('ms25_euler.csv')
    for path in [raw, imu, *([euler] if args.imu_orientation else [])]:
        if not path.is_file():
            parser.error(f'Missing input: {path}')
    rclpy.init(args=ros_args)
    node = rclpy.create_node('nclt_se3_publisher')
    cloud_pub = node.create_publisher(PointCloud2, '/nclt/velodyne_points', 10)
    imu_pub = node.create_publisher(Imu, '/nclt/imu', 200)
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    events = iter(sensor_events(iter(raw_scans(raw, args.scan_period, args.start_offset, args.max_frames)), imu))
    event = next(events, None)
    if event is None:
        node.destroy_node()
        rclpy.shutdown()
        parser.error('No scans at this --start-offset')
    origin = event[0]
    attitudes = (imu_samples(euler, origin - 100_000, value_count=3)
                 if args.imu_orientation else iter(()))
    next_attitude = next(attitudes, None)
    attitude = None
    wall_start = time.monotonic() + args.startup_delay
    counts = {'cloud': 0, 'imu': 0}
    done = False

    def tick():
        nonlocal event, done, attitude, next_attitude
        elapsed = time.monotonic() - wall_start
        if elapsed < 0:
            return
        target = origin + int(elapsed * args.rate * 1e6)
        # Keep clock at the next acquired event while decoding/catching up.
        clock_pub.publish(Clock(clock=ros_stamp(min(target, event[0]))))
        for _ in range(500):
            if event[0] > target:
                break
            utime, kind, value = event
            if kind == 'imu':
                while next_attitude is not None and next_attitude[0] <= utime:
                    attitude = next_attitude
                    next_attitude = next(attitudes, None)
                angles = attitude[1] if attitude and utime - attitude[0] <= 50_000 else None
                imu_pub.publish(imu_message(utime, value, angles))
            else:
                cloud_pub.publish(cloud_message(value))
            counts[kind] += 1
            if kind == 'cloud' and (counts['cloud'] == 1 or counts['cloud'] % 100 == 0):
                node.get_logger().info(f'Published {counts["cloud"]} raw scans')
            next_event = next(events, None)
            if next_event is None:
                clock_pub.publish(Clock(clock=ros_stamp(utime)))
                done = True
                timer.cancel()
                node.get_logger().info(f'Finished {args.date}: {counts}')
                return
            event = next_event

    timer = node.create_timer(0.005, tick, clock=RclClock(clock_type=ClockType.STEADY_TIME))
    node.get_logger().info(f'{args.date}: raw packets + MS25; rate={args.rate}; '
        f'start_offset={args.start_offset}s; imu_orientation={args.imu_orientation}; '
        '/nclt/velodyne_points, /nclt/imu, /clock')
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.1)
        if done:
            cloud_pub.wait_for_all_acked(Duration(seconds=2))
            imu_pub.wait_for_all_acked(Duration(seconds=2))
    except KeyboardInterrupt:
        pass
    finally:
        events.close()
        if args.imu_orientation:
            attitudes.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
