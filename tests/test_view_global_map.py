"""Check scalar attributes stay aligned with display points and coloring."""
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools.view_global_map import load_display_cloud, scalar_colors, set_cloud_colors


class GlobalMapDisplayTest(unittest.TestCase):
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


if __name__ == '__main__':
    unittest.main(verbosity=2)
