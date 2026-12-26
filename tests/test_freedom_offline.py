"""FreeDOM offline Session processing: input validation, dynamic removal and protection."""
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'install/freedom/lib/freedom/freedom_offline'
CONFIG = ROOT / 'src/Lifelong/FreeDOM/config/indoor_stairs.yaml'


def write_pcd(path, points):
    lines = [
        'VERSION .7',
        'FIELDS x y z intensity',
        'SIZE 4 4 4 4',
        'TYPE F F F F',
        'COUNT 1 1 1 1',
        f'WIDTH {len(points)}',
        'HEIGHT 1',
        f'POINTS {len(points)}',
        'DATA ascii',
    ]
    lines += [f'{x:.6f} {y:.6f} {z:.6f} 10' for x, y, z in points]
    path.write_text('\n'.join(lines) + '\n')


def read_ascii_pcd(path):
    lines = path.read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if line.strip() == 'DATA ascii')
    return np.loadtxt(lines[start + 1:], ndmin=2)


class FreedomOfflineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not (BINARY.is_file() and CONFIG.is_file()):
            raise unittest.SkipTest('freedom_offline is not built')

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def make_session(self):
        session = self.root / 'session'
        (session / 'Scans').mkdir(parents=True)
        frames = 5
        poses = np.tile(np.eye(4), (frames, 1, 1))
        np.savetxt(session / 'optimized_poses.txt', poses[:, :3].reshape(frames, 12), fmt='%.17g')
        np.savetxt(session / 'times.txt', [100.0 + i for i in range(frames)])
        (session / 'session.yaml').write_text(yaml.safe_dump(dict(
            version=1, keyframes=frames, scan_frame='sensor',
            pose_convention='parent_from_sensor', scan_kind='single')))

        wall = [(20.0, float(y), float(z))
                for y in np.arange(-10.0, 10.01, 0.5)
                for z in np.arange(-2.0, 2.01, 0.2)]
        for frame in range(frames):
            points = list(wall)
            x0 = 5.0 + frame
            points += [(float(x0 + dx), float(dy), float(dz))
                       for dx in np.arange(0.0, 0.6, 0.1)
                       for dy in np.arange(0.0, 0.6, 0.1)
                       for dz in np.arange(0.0, 0.6, 0.1)]
            write_pcd(session / 'Scans' / f'{frame:06d}.pcd', points)
        return session

    def run_tool(self, session, output, *extra):
        return subprocess.run(
            [str(BINARY), '--session', str(session), '--output', str(output),
             '--config', str(CONFIG), *map(str, extra)],
            capture_output=True, text=True, timeout=60)

    def test_static_map_and_dynamic_removal(self):
        session = self.make_session()
        before = {path.relative_to(session): path.read_bytes()
                  for path in session.rglob('*') if path.is_file()}
        output = self.root / 'result'
        result = self.run_tool(session, output)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)

        for name in ('static_map_point.pcd', 'static_map_voxel.pcd', 'dynamic_points.pcd',
                     'freedom_offline.yaml', 'freedom_config.yaml',
                     'optimized_poses.txt', 'times.txt'):
            self.assertTrue((output / name).is_file(), name)
        report = yaml.safe_load((output / 'freedom_offline.yaml').read_text())
        self.assertEqual(report['keyframes'], 5)
        self.assertEqual(report['processed_frames'], 5)
        self.assertGreater(report['static_map_point_points'], 0)
        self.assertEqual(report['dynamic_points'], 'dynamic_points.pcd')

        points = read_ascii_pcd(output / 'static_map_point.pcd')
        self.assertGreater(len(points), 0)
        # Cubes at x=5 and x=6 are freed by later scans; the wall at x=20 remains.
        self.assertFalse(np.any(points[:, 0] < 6.9))
        self.assertGreater(np.sum(points[:, 0] > 19.0), 800)
        dynamic = read_ascii_pcd(output / 'dynamic_points.pcd')
        self.assertEqual(report['dynamic_points_count'], len(dynamic))
        self.assertGreater(len(dynamic), 0)
        self.assertTrue(np.all(dynamic[:, 0] < 6.9))

        after = {path.relative_to(session): path.read_bytes()
                 for path in session.rglob('*') if path.is_file()}
        self.assertEqual(before, after)

    def test_reject_output_inside_session_and_nonempty_output(self):
        session = self.make_session()
        nested = session / 'nested'
        self.assertNotEqual(self.run_tool(session, nested).returncode, 0)
        self.assertFalse(nested.exists())

        output = self.root / 'result'
        output.mkdir()
        (output / 'keep.txt').write_text('keep')
        self.assertNotEqual(self.run_tool(session, output).returncode, 0)
        self.assertEqual((output / 'keep.txt').read_text(), 'keep')


if __name__ == '__main__':
    unittest.main()
