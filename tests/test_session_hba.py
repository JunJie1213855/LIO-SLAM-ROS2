"""Validate RPGO/HBA pose conventions, original-data preservation and map gauge."""
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from tools.session_hba import export_map, prepare, read_hba_poses


def write_cloud(path, row):
    path.write_bytes(b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                     b'COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n'
                     + np.array([row], dtype='<f4').tobytes())


class SessionHBATest(unittest.TestCase):
    def test_prepare_and_export_restore_original_map_coordinates_and_intensity(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); session = root / 'session'; (session / 'Scans').mkdir(parents=True)
            matrices = np.tile(np.eye(4), (2, 1, 1))
            matrices[:, :3, :3] = Rotation.from_euler('z', 90, degrees=True).as_matrix()
            matrices[0, :3, 3] = [10,20,3]; matrices[1, :3, 3] = [11,20,3]
            source = matrices[:, :3, :].reshape(-1,12)
            np.savetxt(session / 'optimized_poses.txt', source, fmt='%.17g')
            np.savetxt(session / 'times.txt', [1.,2.])
            (session / 'session.yaml').write_text(yaml.safe_dump(dict(keyframes=2,
                scan_frame='sensor',pose_convention='parent_from_sensor')))
            write_cloud(session / 'Scans/000000.pcd', [1,0,0,7])
            write_cloud(session / 'Scans/000001.pcd', [0,1,0,13])
            before = (session / 'optimized_poses.txt').read_bytes()
            work = root / 'hba'; prepare(session, work)
            self.assertEqual((work / 'pcd').resolve(), (session / 'Scans').resolve())
            np.testing.assert_allclose(read_hba_poses(work / 'pose.json',2), matrices, atol=1e-12)
            relative = np.linalg.inv(matrices[0]) @ matrices
            q = Rotation.from_matrix(relative[:, :3, :3]).as_quat()
            np.savetxt(work / 'pose.json',np.column_stack([relative[:, :3, 3],q[:, [3,0,1,2]]]))
            output = root / 'map.pcd'; export_map(work,output,0.)
            import open3d as o3d
            cloud = o3d.t.io.read_point_cloud(str(output))
            np.testing.assert_allclose(cloud.point.positions.numpy(), [[10,21,3],[10,20,3]], atol=1e-6)
            np.testing.assert_allclose(cloud.point.intensity.numpy().reshape(-1), [7,13])
            self.assertEqual((session / 'optimized_poses.txt').read_bytes(), before)
            np.testing.assert_allclose(np.loadtxt(work / 'hba_optimized_poses_map.txt'), source, atol=1e-12)
            with self.assertRaises(ValueError):prepare(session,work)
            with self.assertRaises(ValueError):export_map(work,output,0.)


if __name__ == '__main__':
    unittest.main(verbosity=2)
