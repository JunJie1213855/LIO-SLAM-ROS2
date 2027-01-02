"""Check the SessionAlign migration to the unified BA package."""
from argparse import Namespace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/Lifelong/SessionAlign'))
from session_align.solid2ba import export_frames
from session_align.stages import stage_config
from session_align.workflow import run_ba


class UniBAWorkflowTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.frames = []
        for i in range(2):
            scan = self.root / f'{i}.pcd'
            scan.write_text('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                            'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\n'
                            'POINTS 2\nDATA ascii\n0 0 0 7\n0 1 0 8\n')
            self.frames.append((float(i), 'source', i, scan, np.array([float(i), 0., 0.]), Rotation.identity()))

    def options(self, method):
        return Namespace(method=method, voxel=2., hba_layers=2, threads=1,
                         algorithm_parameters={}, graph_file=None)

    def test_native_session_export(self):
        output = self.root / 'export'
        export_frames(self.frames, output)
        self.assertEqual(sorted(p.name for p in (output / 'session/Scans').iterdir()), ['000000.pcd', '000001.pcd'])
        poses = np.loadtxt(output / 'session/optimized_poses.txt')
        np.testing.assert_allclose(poses[:, 3], [0., 1.])
        self.assertEqual((output / 'session/Scans/000000.pcd').read_bytes(), self.frames[0][3].read_bytes())
        self.assertFalse((output / 'hba').exists())
        self.assertFalse((output / 'balm').exists())
        with self.assertRaises(ValueError):
            export_frames(self.frames, output)

    def test_method_alias_and_parameter_forwarding(self):
        task = self.root / 'task.yaml'
        task.write_text(yaml.safe_dump(dict(method='balm2', update='update.yaml',
                                           output_dir='output', visualization='live',
                                           algorithm_parameters={'hba.final_global_ba': False})))
        options = stage_config('ba', task)
        self.assertEqual(options.method, 'balm')
        self.assertEqual(options.algorithm_parameters, {'hba.final_global_ba': False})

    def test_both_modes_call_unified_package(self):
        for method in ['balm', 'hba', 'ada_hba']:
            work = self.root / method / 'input'
            def native(package, executable, config, parameters):
                self.assertEqual((package, executable), ('uni_ba', 'uni_ba'))
                self.assertEqual(parameters['algorithm'], method)
                self.assertFalse(parameters['factors.odometry_enabled'])
                result = Path(parameters['output_dir'])
                result.mkdir()
                (result / 'optimized_poses.txt').write_bytes(
                    (Path(parameters['session_dir']) / 'optimized_poses.txt').read_bytes())
            with patch('session_align.workflow.run_node', side_effect=native):
                result = run_ba(self.options(method), work, self.frames, work.parent / 'run.yaml')
            np.testing.assert_allclose(result[:, 0, 3], [0., 1.])

    @unittest.skipUnless((ROOT / 'install/uni_ba/lib/uni_ba/uni_ba').is_file(), 'Build uni_ba')
    def test_real_unified_solver_and_preview(self):
        graph = self.root / 'graph.txt'
        info = ' '.join('100' if i == j else '0' for i in range(6) for j in range(i, 6))
        graph.write_text(f'ODOM 0 1 1 0 0 0 0 0 1 {info}\n')
        preview = self.root / 'preview'
        preview.mkdir()
        for method in ['balm', 'hba', 'ada_hba']:
            options = self.options(method)
            options.graph_file = graph
            options.algorithm_parameters = {'factors.lidar_ba_enabled': False,
                                            'factors.odometry_enabled': True}
            work = self.root / method / 'input'
            result = run_ba(options, work, self.frames, work.parent / 'run.yaml', preview)
            np.testing.assert_allclose(result[:, 0, 3], [0., 1.], atol=1e-6)
            self.assertEqual(np.loadtxt(preview / 'current.txt').shape, (2, 12))


if __name__ == '__main__':
    unittest.main()
