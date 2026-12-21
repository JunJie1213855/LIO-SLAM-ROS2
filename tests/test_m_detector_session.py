"""Synthetic end-to-end checks for native RPGO Session input (requires built m_detector)."""
from pathlib import Path
import hashlib
import re
import subprocess
import tempfile
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'install/m_detector/lib/m_detector/load_cloud_rgb'


@unittest.skipUnless(BINARY.is_file(), 'Build m_detector and source install/setup.bash first')
class MDetectorSessionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.session = self.root / 'session'
        (self.session / 'Scans').mkdir(parents=True)
        pose = np.array([[0., -1., 0., 10.], [1., 0., 0., 20.], [0., 0., 1., 1.]])
        np.savetxt(self.session / 'optimized_poses.txt', np.tile(pose.reshape(1, 12), (4, 1)))
        np.savetxt(self.session / 'times.txt', 1700000000. + np.arange(4) * .1)
        (self.session / 'session.yaml').write_text(yaml.safe_dump(dict(
            version=1, keyframes=4, scan_frame='sensor', pose_convention='parent_from_sensor')))
        x, y, z = np.meshgrid(np.linspace(5, 8, 6), np.linspace(-.5, .5, 6), np.linspace(-.5, .5, 6))
        points = np.column_stack([x.ravel(), y.ravel(), z.ravel(), np.ones(x.size)])
        header = ('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                  f'COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n')
        for i in range(4):
            with (self.session / 'Scans' / f'{i:06d}.pcd').open('w') as f:
                f.write(header)
                np.savetxt(f, points)
        config = yaml.safe_load((ROOT / 'src/Lifelong/LAMM/M-detector/config/load_config_avia.yaml').read_text())
        params = {}
        def flatten(d, prefix=''):
            for k, v in d.items():
                if isinstance(v, dict):
                    flatten(v, prefix + k + '.')
                elif v is not None:
                    params[prefix + k] = v
        flatten(config)
        params.update(session_dir=str(self.session), output_dir=str(self.root / 'result'), is_rgb=False,
                      setting_path=str(ROOT / 'src/Lifelong/LAMM/M-detector/config/config_multi_mapping.yaml'))
        params.update({'dyn_obj.points_num_perframe': 1024, 'dyn_obj.buffer_size': 10000,
                       'dyn_obj.max_depth_map_num': 2, 'dyn_obj.dyn_windows_num': 2})
        self.params = params

    def run_node(self):
        path = self.root / 'params.yaml'
        path.write_text(yaml.safe_dump({'/**': {'ros__parameters': self.params}}))
        return subprocess.run([str(BINARY), '--ros-args', '--params-file', str(path)],
                              capture_output=True, text=True, timeout=90)

    def test_reject_invalid_input_before_creating_output(self):
        (self.session / 'Scans/000003.pcd').unlink()
        result = self.run_node()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('mismatched scans', result.stderr)
        self.assertFalse((self.root / 'result').exists())

    def test_reject_nested_and_existing_output(self):
        self.params['output_dir'] = str(self.session / 'nested')
        self.assertIn('outside', self.run_node().stderr)
        self.assertFalse((self.session / 'nested').exists())
        self.params['output_dir'] = str(self.root)
        self.assertIn('already exist', self.run_node().stderr)

    def test_reject_incomplete_and_reversed_timestamps(self):
        marker = self.session / 'session.incomplete'
        marker.touch()
        self.assertIn('not finalized', self.run_node().stderr)
        marker.unlink()
        np.savetxt(self.session / 'times.txt', [2., 1., 3., 4.])
        self.assertIn('invalid timestamp', self.run_node().stderr)
        self.assertFalse((self.root / 'result').exists())

    def test_local_scan_world_pose_and_seconds_two_passes(self):
        import open3d as o3d
        before = {str(p): hashlib.sha256(p.read_bytes()).digest() for p in self.session.rglob('*') if p.is_file()}
        result = self.run_node()
        self.assertEqual(result.returncode, 0, result.stderr[-4000:] + result.stdout[-4000:])
        output = self.root / 'result'
        cloud = o3d.io.read_point_cloud(str(output / 'twice_saved/twice_scan.pcd'))
        points = np.asarray(cloud.points)
        self.assertGreater(len(points), 0, result.stdout[-4000:])
        self.assertTrue(np.all(points[:, 0] >= 9.49) and np.all(points[:, 0] <= 10.51))
        self.assertTrue(np.all(points[:, 1] >= 24.99) and np.all(points[:, 1] <= 28.01))
        log = (output / 'twice_saved/log.txt').read_text()
        times = [float(v) for v in re.findall(r'^\d+lidar time ([^ \n]+)$', log, re.M)]
        self.assertEqual(len(times), 8)
        self.assertTrue(np.all(np.diff(times) > 0), times)
        np.testing.assert_allclose(times, np.arange(8) * .1, atol=1e-6)
        for name, digest in before.items():
            self.assertEqual(hashlib.sha256(Path(name).read_bytes()).digest(), digest)


if __name__ == '__main__':
    unittest.main()
