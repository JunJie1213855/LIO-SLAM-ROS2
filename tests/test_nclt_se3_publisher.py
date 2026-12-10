"""Checks for NCLT raw packet decoding and matching SE3-LIO calibration."""
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
import yaml

from tools.nclt_se3_publisher import (HEADER, MAGIC, POINT_DTYPE, RAW_DTYPE,
    cloud_message, imu_message, raw_packets, raw_scans, ros_stamp, sensor_events)


def packet(utime, xyz=(20200, 19600, 20600), intensity=42, ring=31):
    return HEADER.pack(*MAGIC, 1, utime, 0) + struct.pack('<HHHBB', *xyz, intensity, ring)


class RawNCLTTests(unittest.TestCase):
    def test_packet_times_scan_boundaries_and_point_layout(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'hits.bin'
            path.write_bytes(b''.join(packet(t) for t in [1_000_000, 1_000_553, 1_099_999, 1_100_001]))
            scans = list(raw_scans(path))
            self.assertEqual([(s.start_us, s.end_us, len(s.points)) for s in scans],
                [(1_000_000, 1_099_999, 3), (1_100_001, 1_100_001, 1)])
            self.assertEqual(RAW_DTYPE.itemsize, 8)
            self.assertEqual(POINT_DTYPE.itemsize, 24)
            cloud = cloud_message(scans[0])
            self.assertEqual(cloud.header.frame_id, 'nclt_lidar')
            self.assertEqual([(f.name, f.offset) for f in cloud.fields],
                [('x', 0), ('y', 4), ('z', 8), ('intensity', 12), ('ring', 16), ('time', 20)])
            points = np.frombuffer(cloud.data, dtype=POINT_DTYPE)
            np.testing.assert_array_equal(points[['x','y','z']].tolist(), [(1.,2.,-3.)]*3)
            np.testing.assert_allclose(points['time'], [0., .000553, .099999], atol=1e-8)
            self.assertTrue((points['intensity'] == 42).all())
            self.assertTrue((points['ring'] == 31).all())
            self.assertEqual(len(list(raw_scans(path, max_frames=1))), 1)
            self.assertEqual(next(raw_packets(path, start_offset=.1))[0], 1_100_001)

    def test_invalid_or_truncated_packets_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'hits.bin'
            for content in [b'123', packet(1)[:-1], HEADER.pack(0,0,0,0,1,1,0)+b'0'*8,
                            packet(2)+packet(1)]:
                with self.subTest(content=content[:24]):
                    path.write_bytes(content)
                    with self.assertRaises(ValueError):
                        list(raw_packets(path))

    def test_imu_axes_units_and_timestamp(self):
        message = imu_message(1_234_567, np.array([9,8,7,1,2,-9.8,.1,.2,.3]))
        self.assertEqual((message.header.stamp.sec, message.header.stamp.nanosec), (1,234_567_000))
        self.assertEqual((message.linear_acceleration.x, message.linear_acceleration.y,
                          message.linear_acceleration.z), (1.,-2.,9.8))
        self.assertEqual((message.angular_velocity.x, message.angular_velocity.y,
                          message.angular_velocity.z), (.1,-.2,-.3))
        self.assertEqual(message.orientation_covariance[0], -1.)
        self.assertEqual(ros_stamp(1328211274582170).nanosec, 582_170_000)

        oriented = imu_message(1_234_567, np.zeros(9), np.array([0., 0., np.pi / 2]))
        self.assertEqual(oriented.orientation_covariance[0], 0.)
        np.testing.assert_allclose([oriented.orientation.x, oriented.orientation.y,
                                    oriented.orientation.z, oriented.orientation.w],
                                   [0., 0., -np.sqrt(.5), np.sqrt(.5)])

    def test_scan_delivery_uses_acquisition_end_and_final_imu_bracket(self):
        with tempfile.TemporaryDirectory() as folder:
            raw = Path(folder) / 'hits.bin'
            imu = Path(folder) / 'ms25.csv'
            raw.write_bytes(packet(1_000_000)+packet(1_099_000))
            imu.write_text('990000,0,0,0,0,0,-9.8,0,0,0\n'
                           '1050000,0,0,0,0,0,-9.8,0,0,0\n'
                           '1100000,0,0,0,0,0,-9.8,0,0,0\n')
            events = list(sensor_events(iter(raw_scans(raw)), imu))
            self.assertEqual([(t,kind) for t,kind,_ in events],
                [(990_000,'imu'), (1_050_000,'imu'), (1_099_000,'cloud'), (1_100_000,'imu')])

    def test_frontend_and_backend_calibration_match(self):
        root = Path(__file__).resolve().parents[1]
        front = yaml.safe_load((root/'src/Location/SE3LIO/ros/ros2/config/nclt.yaml').read_text())['/**']['ros__parameters']
        back = yaml.safe_load((root/'src/RPGO/config/adapter/se3_lio_nclt.yaml').read_text())['loop_backend_node']['ros__parameters']
        matrix = np.array(front['sensors']['R_exts']).reshape(3,3)
        np.testing.assert_allclose(matrix.T @ matrix, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(matrix), 1.)
        np.testing.assert_allclose(front['sensors']['t_exts'], back['body_from_sensor'][:3])
        self.assertEqual(front['odom_frame_id'], back['odom_frame_id'])
        self.assertEqual(front['body_frame_id'], back['body_frame_id'])
        super_lio = yaml.safe_load((root/'src/Location/SuperLIO/config/common/nclt_raw.yaml').read_text())['/**']['ros__parameters']
        extrinsic = super_lio['lio.extrinsic.lidar_imu']
        np.testing.assert_allclose(extrinsic[:3], front['sensors']['t_exts'])
        np.testing.assert_allclose(np.array(extrinsic[3:]).reshape(3, 3, order='F'), matrix)


if __name__ == '__main__':
    unittest.main(verbosity=2)
