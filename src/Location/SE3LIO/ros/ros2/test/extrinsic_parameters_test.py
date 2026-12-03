#!/usr/bin/env python3
"""Check the installed ROS 2 node's t/R parsing, matrix order and validation.

Run after sourcing install/setup.bash:
    python3 src/Location/SE3LIO/ros/ros2/test/extrinsic_parameters_test.py
"""
import os
from pathlib import Path
import resource
import signal
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
import yaml


class ExtrinsicParametersTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = str(Path(get_package_prefix('se3_lio')) / 'lib/se3_lio/lio_node')
        cls.configs = Path(__file__).resolve().parents[1] / 'config'
        os.environ.update(ROS_DOMAIN_ID='178', ROS_LOCALHOST_ONLY='1')
        cls.environment = dict(os.environ)
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
        rclpy.init()
        cls.probe = rclpy.create_node('extrinsic_parameters_test')

    @classmethod
    def tearDownClass(cls):
        cls.probe.destroy_node()
        rclpy.shutdown()

    def run_node(self, sensors=None, config=None, error=None):
        with tempfile.TemporaryDirectory(prefix='se3-extrinsic-test-') as folder:
            folder = Path(folder)
            if config is None:
                config = folder / 'params.yaml'
                parameters = {'imu_topic': '/imu/data'}
                if sensors:
                    parameters['sensors'] = sensors
                config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
            with (folder / 'node.log').open('w+') as log:
                process = subprocess.Popen([self.node, '--ros-args', '--params-file', str(config)],
                    env=self.environment, stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        log.seek(0)
                        output = log.read()
                        if error is not None and process.poll() is not None:
                            self.assertNotEqual(process.returncode, 0)
                            self.assertIn(error, output)
                            return
                        if error is None and 'Adaptive voxelization:' in output:
                            self.assertIsNone(process.poll(), output)
                            # A service response proves construction and executor
                            # startup finished before SIGINT tests clean shutdown.
                            client = self.probe.create_client(GetParameters, '/se3_lio_node/get_parameters')
                            try:
                                self.assertTrue(client.wait_for_service(timeout_sec=5))
                                request = GetParameters.Request(names=['sensors.R_exts'])
                                future = client.call_async(request)
                                rclpy.spin_until_future_complete(self.probe, future, timeout_sec=5)
                                self.assertTrue(future.done(), output)
                                self.assertEqual(len(future.result().values[0].double_array_value), 9)
                                settings = yaml.safe_load(Path(config).read_text())['/**']['ros__parameters']
                                topic = settings.get('lidar_topic', '/lidar/points')
                                expected_type = ('livox_ros_driver2/msg/CustomMsg'
                                    if settings.get('lidar_type', 'velodyne') == 'livox'
                                    else 'sensor_msgs/msg/PointCloud2')
                                deadline = time.monotonic() + 5
                                while time.monotonic() < deadline:
                                    subscriptions = self.probe.get_subscriptions_info_by_topic(topic)
                                    if any(info.node_name == 'se3_lio_node' and info.topic_type == expected_type
                                           for info in subscriptions):
                                        break
                                    rclpy.spin_once(self.probe, timeout_sec=0.05)
                                else:
                                    self.fail(f'{config}: missing {expected_type} subscription on {topic}')
                            finally:
                                self.probe.destroy_client(client)
                            lines = output.split('LiDAR extrinsic:', 1)[1].strip().splitlines()[:4]
                            return np.array([[float(v) for v in line.split()] for line in lines])
                        self.assertTrue(process.poll() is None or error is not None, output)
                        time.sleep(0.02)
                    self.fail(f'Node did not reach expected state: {output}')
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        process.wait(timeout=10)
                        self.assertEqual(process.returncode, 0)

    def test_nonidentity_rotation_is_row_major(self):
        matrix = self.run_node({'t_exts': [1.0, 2.0, 3.0],
            'R_exts': [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]})
        np.testing.assert_array_equal(matrix, [[0, -1, 0, 1], [1, 0, 0, 2],
                                               [0, 0, 1, 3], [0, 0, 0, 1]])

    def test_defaults_are_identity(self):
        np.testing.assert_array_equal(self.run_node(), np.eye(4))

    def test_all_shipped_ros2_configs(self):
        for config in sorted(self.configs.glob('*.yaml')):
            with self.subTest(config=config.name):
                sensors = yaml.safe_load(config.read_text())['/**']['ros__parameters']['sensors']
                self.assertNotIn('q_exts', sensors)
                matrix = self.run_node(config=config)
                np.testing.assert_allclose(matrix[:3, :3], np.array(sensors['R_exts']).reshape(3, 3), atol=1e-6)
                np.testing.assert_allclose(matrix[:3, 3], sensors['t_exts'], atol=1e-6)

    def test_rejects_invalid_extrinsics(self):
        cases = [
            ({'t_exts': [0.0, 0.0]}, 'requires 3 values'),
            ({'R_exts': [1.0, 0.0, 0.0]}, '9 row-major values'),
            ({'t_exts': [float('nan'), 0.0, 0.0]}, 'only finite values'),
            ({'R_exts': [float('inf')] * 9}, 'only finite values'),
            ({'R_exts': [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]}, 'R^T R = I'),
            ({'R_exts': [-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]}, 'det(R) = +1'),
            ({'q_exts': [1.0, 0.0, 0.0, 0.0]}, 'was replaced by sensors.R_exts'),
        ]
        for sensors, error in cases:
            with self.subTest(sensors=sensors):
                self.run_node(sensors=sensors, error=error)


if __name__ == '__main__':
    unittest.main(verbosity=2)
