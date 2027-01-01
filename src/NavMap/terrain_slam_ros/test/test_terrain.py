"""Deterministic radial profiles with the Airy YAML geometry."""
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from terrain import project


class TerrainTest(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((ROOT / 'config/terrain_airy.yaml').read_text())[
            'terrain_scan']['ros__parameters']
        self.x = np.arange(1.1, 6.0, 0.2)
        self.z = -self.cfg['sensor_height'] + np.maximum(self.x - 2.1, 0) * np.tan(np.deg2rad(15))

    def ray(self, heights, extra=()):
        pts = np.column_stack((self.x, np.zeros_like(self.x), heights))
        ranges, grid = project(np.vstack([pts, *extra]), self.cfg)
        return ranges[len(ranges)//2], grid[len(grid)//2, len(grid)//2:]

    def test_ramp_and_crest(self):
        hit, grid = self.ray(self.z)
        self.assertTrue(np.isinf(hit))
        self.assertEqual(grid[20], 0)
        self.assertEqual(grid[35], -1)

    def test_obstacle_on_ramp_and_occlusion(self):
        hit, grid = self.ray(self.z, [[self.x[14], 0., self.z[14]+0.25],
                                       [self.x[20], 0., self.z[20]+0.4]])
        self.assertAlmostEqual(hit, self.x[14], places=4)
        self.assertEqual(grid[round(self.x[14]/0.2)], 100)
        self.assertEqual(grid[26], -1)

    def test_steep_grade_is_cost_only(self):
        hit, grid = self.ray(-0.8 + np.maximum(self.x-2.1, 0)*0.5)
        self.assertTrue(np.isinf(hit))
        self.assertEqual(grid[20], 100)

    def test_start_on_incline(self):
        for angle in (15, -15):
            hit, grid = self.ray(-0.8 + self.x*np.tan(np.deg2rad(angle)))
            self.assertTrue(np.isinf(hit))
            self.assertEqual(grid[20], 0)

    def test_gap_with_rising_back_surface(self):
        z = self.z.copy()
        z[6:12] = np.nan
        hit, grid = self.ray(z)
        self.assertTrue(np.isinf(hit))
        self.assertEqual(grid[24], -1)

    def test_step(self):
        hit, grid = self.ray(np.where(self.x > 3., -0.5, -0.8))
        self.assertAlmostEqual(hit, 3.1, places=4)
        self.assertEqual(grid[round(self.x[10]/0.2)], 100)

    def test_missing_floor(self):
        hit, grid = self.ray(np.zeros_like(self.x))
        self.assertAlmostEqual(hit, 1.1, places=4)
        self.assertNotIn(0, grid)
        hit, grid = self.ray(np.where(self.x < 2., -0.8, np.nan))
        self.assertTrue(np.isinf(hit))
        self.assertEqual(grid[20], -1)


if __name__ == '__main__':
    unittest.main()
