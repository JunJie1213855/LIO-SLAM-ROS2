"""Exercise the shared native reader/exporter used by HBA and BALM2."""
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


class BASessionInputTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.build.cleanup)
        cls.binary = Path(cls.build.name) / 'probe'
        pkg = subprocess.run(['pkg-config', '--cflags', '--libs', 'pcl_io'], capture_output=True, text=True)
        if pkg.returncode == 0:
            flags = shlex.split(pkg.stdout)
        else:
            # Some ROS development images ship PCL headers/libraries without .pc files.
            includes = sorted(Path('/usr/include').glob('pcl-*'))
            if not includes:
                raise unittest.SkipTest('PCL development headers are required')
            flags = ['-I'+str(includes[-1]), '-I/usr/include/eigen3', '-lpcl_io', '-lpcl_common']
        subprocess.run(['g++', '-std=c++17', '-O0', str(ROOT/'tests/ba_session_probe.cpp'),
                        '-I'+str(ROOT/'src/BA/common'), '-o', str(cls.binary), *flags], check=True,
                       capture_output=True, text=True)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.session = self.root/'run/session'
        (self.session/'Scans').mkdir(parents=True)
        self.poses = np.tile(np.eye(4), (2,1,1))
        self.poses[:, :3, :3] = [[0,-1,0],[1,0,0],[0,0,1]]
        self.poses[:, :3, 3] = [[10,20,3],[10,21,3]]
        np.savetxt(self.session/'optimized_poses.txt', self.poses[:, :3].reshape(2,12))
        for i in range(2):
            (self.session/'Scans'/f'{i:06d}.pcd').write_text(
                'VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                'COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 0 0 7\n')

    def run_probe(self, *args):
        return subprocess.run([str(self.binary), *map(str,args)], capture_output=True, text=True, timeout=20)

    def test_parent_directory_anchor_intensity_and_source_protection(self):
        source = (self.session/'optimized_poses.txt').read_bytes()
        output = self.root/'result'
        result = self.run_probe(self.session.parent, output)
        self.assertEqual(result.returncode, 0, result.stderr)
        np.testing.assert_allclose(np.loadtxt(output/'optimized_poses.txt'), self.poses[:, :3].reshape(2,12), atol=1e-12)
        raw = (output/'optimized_map.pcd').read_bytes().split(b'DATA binary\n',1)[1]
        np.testing.assert_allclose(np.frombuffer(raw,dtype='<f4').reshape(-1,4), [[10,21,3,7],[10,22,3,7]])
        self.assertTrue((output/'Scans').is_symlink())
        self.assertFalse((output/'.ba_incomplete').exists())
        self.assertEqual((self.session/'optimized_poses.txt').read_bytes(), source)
        self.assertNotEqual(self.run_probe(self.session, output).returncode, 0)
        self.assertNotEqual(self.run_probe(self.session, self.session/'nested').returncode, 0)
        self.assertFalse((self.session/'nested').exists())

    def test_reject_missing_scan_invalid_matrix_and_extra_columns(self):
        scan = self.session/'Scans/000001.pcd'
        backup = scan.read_bytes(); scan.unlink()
        self.assertIn('Missing scan', self.run_probe(self.session).stderr)
        scan.write_bytes(backup)
        path = self.session/'optimized_poses.txt'
        rows = self.poses[:, :3].reshape(2,12).copy(); rows[0,0] = 2
        np.savetxt(path,rows)
        self.assertIn('Invalid rotation', self.run_probe(self.session).stderr)
        np.savetxt(path,np.column_stack([self.poses[:, :3].reshape(2,12), [1,1]]))
        self.assertIn('Extra pose columns', self.run_probe(self.session).stderr)

    def test_reject_incomplete_input_and_timestamp_mismatch(self):
        marker = self.session/'.ba_incomplete'; marker.touch()
        self.assertIn('incomplete', self.run_probe(self.session).stderr)
        marker.unlink()
        (self.session/'times.txt').write_text('1\n')
        self.assertIn('timestamp count', self.run_probe(self.session).stderr)


if __name__ == '__main__':
    unittest.main()
