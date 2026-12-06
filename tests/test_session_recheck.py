"""Offline Session correction: preserve inputs and reject incompatible caches."""
import hashlib
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[1]
BINARY = Path(os.environ.get('RPGO_SESSION_RECHECK_BIN', ROOT / 'build/rpgo/rpgo_session_recheck'))


@unittest.skipUnless(BINARY.is_file(), 'Build rpgo_session_recheck first')
class SessionRecheckTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.session = self.root / 'session'
        self.config = self.root / 'config'
        for name in ['Scans', 'SCDs']:
            (self.session / name).mkdir(parents=True)
        for name in ['backend', 'registration', 'descriptor', 'adapter']:
            (self.config / name).mkdir(parents=True)
        configs = {
            'backend/nclt.yaml': {},
            'registration/nclt.yaml': {'enable_teaserpp': False},
            'descriptor/nclt.yaml': {'descriptor': 'sc', 'sc_num_rings': 2, 'sc_num_sectors': 4},
            'adapter/se3_lio_nclt.yaml': {'body_from_sensor': [0.] * 6},
        }
        for name, params in configs.items():
            (self.config / name).write_text(yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))
        manifest = {'keyframes': 3, 'scan_frame': 'sensor', 'descriptor_frame': 'sensor',
                    'pose_convention': 'parent_from_sensor', 'loop_descriptor': 'sc',
                    'scan_context': {'num_rings': 2, 'num_sectors': 4, 'max_radius': 80., 'lidar_height': 2.}}
        (self.session / 'session.yaml').write_text(yaml.safe_dump(manifest))
        poses = '\n'.join(f'1 0 0 {i} 0 1 0 0 0 0 1 0' for i in range(3)) + '\n'
        for name in ['odom_poses.txt', 'optimized_poses.txt']:
            (self.session / name).write_text(poses)
        (self.session / 'times.txt').write_text('0.000000000\n1.000000000\n2.000000000\n')
        graph = [f'VERTEX_SE3:QUAT {i} {i} 0 0 0 0 0 1' for i in range(3)]
        info = ' '.join('1' if r == c else '0' for r in range(6) for c in range(r, 6))
        graph += [f'EDGE_SE3:QUAT {i} {i+1} 1 0 0 0 0 0 1 {info}' for i in range(2)]
        (self.session / 'singlesession_posegraph.g2o').write_text('\n'.join(graph) + '\n')
        payload = b''.join(struct.pack('<ffff', k * .5, k % 2, 0, 10 + k) for k in range(20))
        header = b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 20\nHEIGHT 1\nPOINTS 20\nDATA binary\n'
        for i in range(3):
            (self.session / 'Scans' / f'{i:06d}.pcd').write_bytes(header + payload)
            (self.session / 'SCDs' / f'{i:06d}.scd').write_text('1 2 3 4\n4 3 2 1\n')

    def run_tool(self, output, *extra):
        return subprocess.run([str(BINARY), '--session', str(self.session), '--output', str(output),
                               '--config-root', str(self.config), '--query-begin', '0', '--query-end', '0',
                               *extra], capture_output=True, text=True, timeout=30)

    def test_saved_descriptors_map_export_and_original_inputs_unchanged(self):
        solid = self.session / 'SOLiDs'
        solid.mkdir()
        for i in range(3):
            (solid / f'{i:06d}.txt').write_text('1 0\n1 0\n')
        originals = {p: hashlib.sha256(p.read_bytes()).digest() for p in self.session.rglob('*') if p.is_file()}
        output = self.root / 'result'
        result = self.run_tool(output, '--save-map', '--map-voxel', '0')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        report = yaml.safe_load((output / 'summary.yaml').read_text())
        self.assertTrue(report['cached_descriptors_used'])
        self.assertEqual(report['map_points'], 60)
        self.assertEqual(report['attempted_candidates'], 0)
        actual = [float(v) for v in (output / 'optimized_poses.txt').read_text().split()]
        expected = [float(v) for v in (self.session / 'odom_poses.txt').read_text().split()]
        self.assertEqual(len(actual), len(expected))
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=9)
        self.assertFalse((output / 'recheck.incomplete').exists())
        self.assertFalse((output / 'session.incomplete').exists())
        manifest = yaml.safe_load((output / 'session.yaml').read_text())
        self.assertEqual(manifest['version'], 1)
        self.assertEqual(manifest['keyframes'], 3)
        self.assertEqual(manifest['pose_convention'], 'parent_from_sensor')
        for directory in ('Scans', 'SCDs', 'SOLiDs'):
            for item in (self.session / directory).iterdir():
                exported = output / directory / item.name
                self.assertEqual(exported.read_bytes(), item.read_bytes())
                self.assertFalse(exported.is_symlink())
        for name in ('odom_poses.txt', 'times.txt'):
            self.assertEqual((output / name).read_bytes(), (self.session / name).read_bytes())
        for path, digest in originals.items():
            self.assertEqual(hashlib.sha256(path.read_bytes()).digest(), digest)
        self.assertEqual({p for p in self.session.rglob('*') if p.is_file()}, set(originals))

    def test_restore_identical_saved_loops_only_once(self):
        graph = self.session / 'singlesession_posegraph.g2o'
        info = ['1' if row == col else '0' for row in range(6) for col in range(row, 6)]
        edge = 'EDGE_SE3:QUAT 0 2 2 0 0 0 0 0 1 ' + ' '.join(info)
        original = graph.read_text() + (edge + '\n') * 3
        graph.write_text(original)
        output = self.root / 'result'
        result = self.run_tool(output)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('Skipped 2 duplicate saved loop records', result.stdout)
        report = yaml.safe_load((output / 'summary.yaml').read_text())
        self.assertEqual(report['existing_loop_measurements'], 1)
        self.assertEqual(report['final_active_loops'], 1)
        written = (output / 'singlesession_posegraph.g2o').read_text()
        self.assertEqual(written.count('EDGE_SE3:QUAT 0 2 '), 1)
        self.assertEqual(graph.read_text(), original)
        self.assertFalse((output / 'optimized_map.pcd').exists())
        self.assertFalse((output / 'SOLiDs').exists())
        replay = self.root / 'recheck_again'
        result = subprocess.run([str(BINARY), '--session', str(output), '--output', str(replay),
                                 '--config-root', str(self.config), '--query-end', '0'],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue((replay / 'session.yaml').is_file())

    def test_reject_conflicting_measurement_or_information_for_same_endpoint_pair(self):
        graph = self.session / 'singlesession_posegraph.g2o'
        original = graph.read_text()
        info = ['1' if row == col else '0' for row in range(6) for col in range(row, 6)]
        edge = ['EDGE_SE3:QUAT', '0', '2', '2', '0', '0', '0', '0', '0', '1', *info]
        for column in (3, 10):
            with self.subTest(column=column):
                conflicting = edge.copy()
                conflicting[column] = '3'
                graph.write_text(original + ' '.join(edge) + '\n' + ' '.join(conflicting) + '\n')
                output = self.root / 'result'
                result = self.run_tool(output)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Conflicting saved loop 0 -> 2', result.stderr)
                self.assertFalse(output.exists())

    def test_refuse_existing_output_or_writing_inside_source(self):
        result = self.run_tool(self.session)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('refusing overwrite', result.stderr)
        result = self.run_tool(self.session / 'new_result')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('outside the source', result.stderr)
        self.assertFalse((self.session / 'new_result').exists())

    def test_refuse_incomplete_session_and_wrong_descriptor_geometry(self):
        marker = self.session / 'session.incomplete'
        marker.touch()
        output = self.root / 'result'
        self.assertIn('not finalized', self.run_tool(output).stderr)
        marker.unlink()
        manifest = yaml.safe_load((self.session / 'session.yaml').read_text())
        manifest['scan_context']['num_rings'] = 3
        (self.session / 'session.yaml').write_text(yaml.safe_dump(manifest))
        result = self.run_tool(output)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('geometry mismatch', result.stderr)
        self.assertFalse(output.exists())


if __name__ == '__main__':
    unittest.main()
