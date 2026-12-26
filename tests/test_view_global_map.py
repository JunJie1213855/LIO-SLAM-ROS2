"""Check scalar attributes stay aligned with display points and coloring."""
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools.core.global_map import (find_dynamic_layer, load_display_cloud, pcd_field_names,
                                   scalar_colors, set_cloud_colors, load_pose_track,
                                   read_pose_matrices)


class GlobalMapDisplayTest(unittest.TestCase):
    def test_dynamic_layer_auto_detection_and_explicit_selection(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            static = root / 'static_map_point.pcd'
            dynamic = root / 'dynamic_points.pcd'
            static.write_text('POINTS 0\n')
            self.assertIsNone(find_dynamic_layer(static))
            dynamic.write_text('POINTS 0\n')
            self.assertEqual(find_dynamic_layer(static), dynamic.resolve())
            self.assertIsNone(find_dynamic_layer(static, disabled=True))
            other = root / 'other.pcd'
            other.write_text('POINTS 0\n')
            self.assertEqual(find_dynamic_layer(static, explicit=other), other.resolve())
            with self.assertRaisesRegex(ValueError, 'differ'):
                find_dynamic_layer(static, explicit=static)
            fields = root / 'fields.pcd'
            fields.write_text('VERSION 0.7\nFIELDS x y z intensity\nDATA binary\n')
            self.assertEqual(pcd_field_names(fields), ['x', 'y', 'z', 'intensity'])

    def test_lod_keeps_coordinates_colors_and_full_source_unchanged(self):
        import open3d as o3d
        from tools.core.map_viewer_gui import lod_indices
        xyz = np.arange(300, dtype=float).reshape(100,3)
        colors = xyz/300
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        cloud.colors = o3d.utility.Vector3dVector(colors)
        ids = lod_indices(100, 13)
        preview = cloud.select_by_index(ids)
        self.assertEqual(len(ids), 13)
        self.assertEqual(len(set(ids)),13)
        np.testing.assert_allclose(np.asarray(preview.points),xyz[ids])
        np.testing.assert_allclose(np.asarray(preview.colors),colors[ids])
        np.testing.assert_allclose(np.asarray(cloud.points),xyz)
        np.testing.assert_allclose(np.asarray(cloud.colors),colors)
        np.testing.assert_array_equal(lod_indices(3,10),[0,1,2])
        self.assertEqual(len(lod_indices(0,10)),0)
        with self.assertRaises(ValueError): lod_indices(100,0)

    def test_intensity_stays_aligned_when_invalid_positions_are_removed(self):
        rows = np.array([[0, 0, 0, 0], [np.nan, 1, 2, 99], [2, 3, 4, 255]], dtype='<f4')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'map.pcd'
            path.write_bytes(b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                             b'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\n'
                             b'POINTS 3\nDATA binary\n' + rows.tobytes())
            original = path.read_bytes()
            cloud, channels = load_display_cloud(path)
            np.testing.assert_allclose(np.asarray(cloud.points), rows[[0, 2], :3])
            np.testing.assert_allclose(channels['intensity'], [0, 255])
            set_cloud_colors(cloud, channels, 'intensity')
            colors = np.asarray(cloud.colors)
            self.assertGreater(colors[0, 2], colors[0, 0])  # low intensity is blue
            self.assertGreater(colors[1, 0], colors[1, 2])  # high intensity is red
            set_cloud_colors(cloud, channels, 'height')
            self.assertTrue(np.isfinite(np.asarray(cloud.colors)).all())
            self.assertEqual(path.read_bytes(), original)
            with self.assertRaisesRegex(ValueError, 'no intensity'):
                set_cloud_colors(cloud, {'height': channels['height']}, 'intensity')

    def test_constant_and_nonfinite_scalars_do_not_create_invalid_colors(self):
        colors, limits = scalar_colors(np.array([7., 7., np.nan, np.inf]))
        self.assertEqual(limits, [7., 7.])
        self.assertTrue(np.isfinite(colors).all())
        np.testing.assert_allclose(colors[0], colors[1])
        np.testing.assert_allclose(colors[2:], 0.4)
        with self.assertRaisesRegex(ValueError, 'No finite scalar'):
            scalar_colors(np.array([np.nan]))

    def test_session_pose_autodetection_keeps_map_coordinates_and_row_ids(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder); session = root/'session'; session.mkdir()
            poses = np.tile(np.eye(4), (2, 1, 1))
            poses[:, :3, 3] = [[10, 20, 3], [11, 22, 4]]
            np.savetxt(session/'optimized_poses.txt', poses[:, :3, :].reshape(-1, 12))
            self.assertIsNone(load_pose_track(root/'optimized_map.pcd'))
            track = load_pose_track(session/'optimized_map.pcd')
            self.assertEqual(track.path, session/'optimized_poses.txt')
            np.testing.assert_allclose(track.matrices, poses)
            self.assertIsNone(load_pose_track(session/'optimized_map.pcd', disabled=True))
            (session/'session.yaml').write_text('keyframes: 3\n')
            with self.assertRaisesRegex(ValueError, 'pose count'):
                load_pose_track(session/'optimized_map.pcd')

    def test_hba_pose_requires_an_explicit_path_and_format(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root/'pose.json'
            np.savetxt(path, [[10,20,3,1,0,0,0], [10,22,3,1,0,0,0]])
            self.assertIsNone(load_pose_track(root/'optimized_map.pcd'))
            with self.assertRaisesRegex(ValueError, 'Cannot infer'):
                load_pose_track(root/'optimized_map.pcd', explicit=path)
            track = load_pose_track(root/'optimized_map.pcd', explicit=path, pose_format='hba')
            np.testing.assert_allclose(track.positions, [[10,20,3], [10,22,3]])

    def test_pose_formats_and_invalid_rotation_are_not_silently_misread(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trajectory.txt'
            np.savetxt(path, [[100, 10, 20, 3, 0, 0, 0, 1]])
            poses = read_pose_matrices(path)
            np.testing.assert_allclose(poses[0, :3, 3], [10,20,3])
            np.savetxt(path, [[10,20,3,1,0,0,0]])
            with self.assertRaisesRegex(ValueError, 'Cannot infer'):
                read_pose_matrices(path)
            np.testing.assert_allclose(read_pose_matrices(path, 'hba')[0, :3, 3], [10,20,3])
            np.savetxt(path, np.zeros((1, 12)))
            with self.assertRaisesRegex(ValueError, 'rotation'):
                read_pose_matrices(path)

    def test_batched_spheres_preserve_every_pose_center_and_radius(self):
        from tools.core.map_viewer_gui import pose_spheres
        positions = np.array([[1,2,3], [8,9,10]], dtype=float)
        mesh = pose_spheres(positions, 0.4)
        vertices = np.asarray(mesh.vertices).reshape(2, -1, 3)
        np.testing.assert_allclose(vertices.mean(axis=1), positions)
        np.testing.assert_allclose(np.linalg.norm(vertices-positions[:, None], axis=2), 0.4)
        self.assertTrue(np.asarray(mesh.triangles).max() < len(mesh.vertices))

    def test_pose_labels_cull_outside_view_and_declutter_large_tracks(self):
        from tools.core.map_viewer_gui import visible_label_indices
        # Orthographic fixture: nearby, overlapping, offscreen, and behind camera.
        positions = np.array([[0,0,0], [0,0,.5], [.8,.8,0], [2,0,0]])
        indices = visible_label_indices(positions, np.eye(4), 1000, 800)
        self.assertEqual(set(indices), {0, 2})
        indices = visible_label_indices(positions, np.eye(4), 1000, 800, step=2)
        self.assertEqual(set(indices), {0, 2})
        perspective = np.eye(4); perspective[3] = [0,0,-1,0]
        self.assertEqual(visible_label_indices(np.array([[0,0,1]]), perspective, 1000, 800), [])
        # Thousands of labels must not overflow the GUI's 16-bit draw indices.
        xy = np.stack(np.meshgrid(np.linspace(-.95,.95,100), np.linspace(-.95,.95,60)), axis=-1).reshape(-1,2)
        dense = np.column_stack([xy, np.zeros(len(xy))])
        result = visible_label_indices(dense, np.eye(4), 8000, 8000)
        self.assertLessEqual(len(result), 1000)
        self.assertEqual(len(result), len(set(result)))
        # Zooming in reveals IDs hidden by the previous overlap.
        matrix = np.eye(4); matrix[0,0] = matrix[1,1] = 20
        close = np.array([[0,0,0], [.02,0,0]])
        self.assertEqual(len(visible_label_indices(close, np.eye(4), 1000,800)), 1)
        self.assertEqual(len(visible_label_indices(close, matrix, 1000,800)), 2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
