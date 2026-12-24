"""Common update method routing, source flattening and transaction regressions."""
from pathlib import Path
from argparse import Namespace
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/Lifelong/SessionAlign'))
from session_align.stages import stage_config
from session_align.update_backends import collect_sources, export_observations, update_backend
from session_align.workflow import frames_for_ba, load_poses, refine


class UpdateBackendTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.paths = []
        for name, stamp in [('A', 10.), ('B', 1.)]:
            source = self.root / name
            (source / 'Scans').mkdir(parents=True)
            poses = np.tile(np.eye(4), (2, 1, 1))
            poses[:, 0, 3] = [0, 1]
            np.savetxt(source / 'optimized_poses.txt', poses[:, :3].reshape(2, 12))
            np.savetxt(source / 'times.txt', [stamp, stamp + 1])
            (source / 'session.yaml').write_text(yaml.safe_dump(dict(version=1, keyframes=2,
                scan_frame='sensor', pose_convention='parent_from_sensor')))
            for i in range(2):
                (source / 'Scans' / f'{i:06d}.pcd').write_text(
                    'VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                    'COUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n0 0 0 7\n0 1 0 8\n')
            self.paths.append(source)

    def task(self, **data):
        path = self.root / 'task.yaml'
        path.write_text(yaml.safe_dump(dict(output_dir='result', **data)))
        return stage_config('update', path)

    def test_method_default_and_invalid_combinations(self):
        self.assertEqual(self.task(session='A').method, 'removert')
        self.assertEqual(self.task(method='elitepp', sessions=['A', 'B']).sessions, self.paths)
        for bad in [dict(method='bad', session='A'), dict(method='removert', sessions=['A']),
                    dict(method='elitepp', session='A', sessions=['B']),
                    dict(method='m_detector', session='A', query='B')]:
            with self.assertRaises(ValueError): self.task(**bad)

    def merged(self):
        merged = self.root / 'AB'
        merged.mkdir()
        track = np.tile(np.eye(4), (4, 1, 1))
        track[:, 0, 3] = [10, 11, 20, 21]
        np.savetxt(merged / 'optimized_poses.txt', track[:, :3].reshape(4, 12))
        sources = {p.name: dict(session_dir=str(p), aligned=True, keyframes=2, first_keyframe=2*i)
                   for i, p in enumerate(self.paths)}
        (merged / 'session.yaml').write_text(yaml.safe_dump(dict(version=1, keyframes=4, scan_frame='sensor',
            pose_convention='parent_from_sensor', source_sessions=sources), sort_keys=False))
        return merged

    def test_flatten_preserves_alignment_for_detector_and_originals_for_elitepp(self):
        merged = self.merged()
        aligned = collect_sources([merged], True)
        original = collect_sources([merged], False)
        self.assertEqual(list(aligned), ['A', 'B'])
        self.assertEqual(aligned['B']['trajectory'][0, 3], 20)
        self.assertEqual(original['B']['trajectory'][0, 3], 0)
        with self.assertRaises(ValueError): collect_sources([merged, self.paths[0]], True)
        (self.paths[0] / 'session.incomplete').touch()
        with self.assertRaises(ValueError): collect_sources([merged], True)

    def test_backend_failure_is_atomic(self):
        args = self.task(method='elitepp', sessions=['A', 'B'])
        with patch('session_align.update_backends.elitepp', side_effect=RuntimeError('backend failed')):
            with self.assertRaisesRegex(RuntimeError, 'backend failed'): update_backend(args)
        self.assertFalse(args.output.exists())
        self.assertFalse(list(self.root.glob('.session-map-*')))

    def test_static_observations_keep_sensor_frame_and_intensity_and_feed_ba(self):
        from scipy.spatial import cKDTree
        import open3d as o3d
        entries = collect_sources([self.paths[0]], True)
        stage = self.root / 'export'
        stage.mkdir()
        # Retain only the first point of each sensor scan, in map coordinates.
        tree = cKDTree([[0, 0, 0], [1, 0, 0]])
        manifest = export_observations(stage, entries, lambda name, i: tree, .01, 1)
        self.assertEqual(manifest[0]['stable_count'], 2)
        cloud = o3d.t.io.read_point_cloud(str(stage / 'stable_frames/A/000001.pcd'))
        np.testing.assert_allclose(cloud.point.positions.numpy(), [[0, 0, 0]])
        np.testing.assert_allclose(cloud.point.intensity.numpy(), [[7]])
        poses = [load_poses(stage / entry['poses'], entry['keyframes']) for entry in manifest]
        self.assertEqual(len(frames_for_ba(stage, manifest, poses, 1, 1)), 2)

    def test_elitepp_real_single_source_exports_standard_result(self):
        try:
            import elitepp
        except ImportError:
            self.skipTest('ELitePP Python package required')
        args = self.task(method='elitepp', sessions=['A'], algorithm_parameters={
            'stable_min_points': 1,
            'dor': {'stats': {'local_max_dist': 1., 'local_z_range': 1., 'ang_res': 10., 'batch_size': 1},
                    'classify': {'dynamic_ratio': 0., 'absolute_dynamic_ratio': 0.,
                        'enable_cluster_removal': False, 'enable_floating_removal': False,
                        'enable_column_propagation': False, 'enable_smoothing': False,
                        'enable_ankle_removal': False, 'enable_in_voxel_recovery': False}}})
        update_backend(args)
        meta = yaml.safe_load((args.output / 'session.yaml').read_text())
        self.assertEqual(meta['method'], 'elitepp')
        self.assertEqual(meta['keyframes'], 2)
        manifest = yaml.safe_load((args.output / 'update.yaml').read_text())
        self.assertEqual(manifest['sessions'][0]['stable_count'], 2)
        self.assertTrue((args.output / 'optimized_map.pcd').is_file())
        config = yaml.safe_load((args.output / 'elitepp/config.yaml').read_text())
        self.assertEqual(config['output_dir'], str(args.output / 'elitepp'))
        self.assertTrue((Path(config['dataset_dir']) / 'A/Scans').is_dir())

    def test_detector_merged_orchestration_keeps_common_frame(self):
        import open3d as o3d
        merged = self.merged()
        args = self.task(method='m_detector', session='AB', algorithm_parameters={'stable_min_points': 1})
        def native(package, binary, config, parameters):
            view = Path(parameters['session_dir'])
            poses = load_poses(view / 'optimized_poses.txt', 2)
            output = Path(parameters['output_dir']) / 'twice_saved'
            output.mkdir(parents=True)
            combined = []
            for i, pose in enumerate(poses):
                xyz = np.array([[0., 0., 0.], [0., 1., 0.]]) @ pose[:3, :3].T + pose[:3, 3]
                combined.extend(xyz)
                o3d.io.write_point_cloud(str(output / f'{i+1}.pcd'), o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz)))
            o3d.io.write_point_cloud(str(output / 'twice_scan.pcd'), o3d.geometry.PointCloud(o3d.utility.Vector3dVector(combined)))
        with patch('session_align.update_backends.run_node', side_effect=native):
            update_backend(args)
        manifest = yaml.safe_load((args.output / 'update.yaml').read_text())
        self.assertEqual(manifest['method'], 'm_detector')
        self.assertEqual([e['stable_count'] for e in manifest['sessions']], [2, 2])
        poses = np.loadtxt(args.output / 'optimized_poses.txt')
        np.testing.assert_allclose(poses[:, 3], [10, 11, 20, 21])
        def ba(options, work, frames, config, preview):
            work.mkdir()
            (work / 'frame_manifest.json').write_text('{}')
            result = np.tile(np.eye(4), (len(frames), 1, 1))
            for matrix, frame in zip(result, frames):
                matrix[:3, :3], matrix[:3, 3] = frame[5].as_matrix(), frame[4]
            return result
        ba_args = Namespace(update=args.output / 'update.yaml', output=self.root / 'refined',
                            stride=2, min_points=1, method='balm2')
        with patch('session_align.workflow.run_ba', side_effect=ba), patch(
                'session_align.workflow.run_removert', side_effect=AssertionError('Must not switch backend')):
            refine(ba_args)
        final = o3d.io.read_point_cloud(str(ba_args.output / 'final_map.pcd'))
        self.assertEqual(len(final.points), 8)  # Includes frames excluded by stride=2.

    @unittest.skipUnless((ROOT / 'install/m_detector/lib/m_detector/load_cloud_rgb').is_file(), 'Build m_detector')
    def test_detector_real_session_through_update_adapter(self):
        from test_m_detector_session import MDetectorSessionTest
        fixture = MDetectorSessionTest()
        fixture.setUp()
        self.addCleanup(fixture.temp.cleanup)
        params = self.root / 'detector.yaml'
        params.write_text(yaml.safe_dump({'/**': {'ros__parameters': fixture.params}}))
        args = self.task(method='m_detector', session=str(fixture.session), params_file=str(params),
                         algorithm_parameters={'stable_min_points': 1})
        update_backend(args)
        data = yaml.safe_load((args.output / 'update.yaml').read_text())
        self.assertEqual(data['sessions'][0]['stable_count'], 4)
        self.assertEqual(data['method'], 'm_detector')
        self.assertTrue((args.output / 'optimized_map.pcd').is_file())

    @unittest.skipUnless((ROOT / 'install/open_lmm/share/open_lmm/config/merge/config.json').is_file(), 'Build open_lmm')
    def test_openlmm_update_methods_and_locked_configuration(self):
        from session_align.openlmm_update import prepare_config, read_json
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('open_lmm'))
        for method in ('hmm_mos', 'erasor'):
            args = self.task(method=method, session='A')
            self.assertEqual(args.method, method)
            settings = self.root / method
            prepare_config(settings, share, share / 'config/merge', method, self.root,
                           self.root / 'native', 'A', 2, {})
            config = read_json(settings / 'update_remover.json')['dynamic_remover']
            self.assertFalse(config['replace_intensity'])
            self.assertEqual(config['model'], method)
            self.assertEqual(config['dynamic_remover_type'], 'online' if method == 'hmm_mos' else 'offline')
            self.assertEqual(read_json(settings / 'map_server.json')['map_server']['enable_map_updater'], True)
            self.assertEqual(read_json(settings / 'optimizer.json')['backend_optimizer']['min_loop_frame_gap'], 3)
            with self.assertRaises(ValueError):
                prepare_config(self.root / (method + '-locked'), share, share / 'config/merge', method,
                    self.root, self.root / 'native', 'A', 2, {'dynamic_remover': {'replace_intensity': True}})
        for method in ('hmm_mos', 'erasor'):
            with self.assertRaises(ValueError): self.task(method=method, session='A', params_file='bad.yaml')
        # JSON comments must not damage quoted paths containing //.
        path = self.root / 'comments.json'
        path.write_text('{"url": "http://example.test", /* comment */ "value": 2 // comment\n}')
        self.assertEqual(read_json(path)['url'], 'http://example.test')

    @unittest.skipUnless((ROOT / 'install/open_lmm_ros/lib/open_lmm_ros/open_lmm_rosnode').is_file() and
        all((ROOT / ('install/open_lmm/lib/libcreate_' + name + '.so')).is_file() for name in ('hmm_mos', 'erasor')),
        'Build open_lmm_ros with HMM-MOS and ERASOR')
    def test_openlmm_real_plugins_through_public_action(self):
        from test_m_detector_session import MDetectorSessionTest
        fixture = MDetectorSessionTest()
        fixture.setUp()
        self.addCleanup(fixture.temp.cleanup)
        # Six significant digits previously exceeded the adapter's 1e-4 check.
        # Exercise real plugin outputs with map-scale offsets and nontrivial rotation.
        from scipy.spatial.transform import Rotation
        poses = np.tile(np.eye(4), (4, 1, 1))
        poses[:, :3, :3] = Rotation.from_euler('z', .123456789123).as_matrix()
        poses[:, :3, 3] = [112.47649911845896, -15.4141375312345, .9999991234567]
        np.savetxt(fixture.session / 'optimized_poses.txt', poses[:, :3].reshape(4, 12), fmt='%.17g')
        for method in ('hmm_mos', 'erasor'):
            args = self.task(method=method, session=str(fixture.session), algorithm_parameters={'stable_min_points': 1})
            args.output = self.root / ('result_' + method)
            update_backend(args)
            data = yaml.safe_load((args.output / 'update.yaml').read_text())
            self.assertEqual(data['method'], method)
            self.assertGreater(data['sessions'][0]['stable_count'], 0)
            self.assertTrue((args.output / 'optimized_map.pcd').is_file())
            import open3d as o3d
            cloud = o3d.t.io.read_point_cloud(str(args.output / 'optimized_map.pcd'))
            self.assertIn('intensity', cloud.point)
            np.testing.assert_allclose(np.loadtxt(args.output / 'optimized_poses.txt'),
                                       np.loadtxt(fixture.session / 'optimized_poses.txt'), atol=1e-4)

    @unittest.skipUnless((ROOT / 'install/open_lmm/share/open_lmm/config/merge/config.json').is_file(), 'Build open_lmm')
    def test_openlmm_failure_is_atomic_and_merge_remains_update_disabled(self):
        import json
        from session_align import backends
        args = self.task(method='hmm_mos', session='A')
        with patch('session_align.openlmm_update.execute_openlmm', side_effect=RuntimeError('native failure')):
            with self.assertRaisesRegex(RuntimeError, 'native failure'): update_backend(args)
        self.assertFalse(args.output.exists())
        self.assertFalse(list(self.root.glob('.session-map-*')))
        native = self.root / 'merge-output'
        native.mkdir()
        (native / 'map_alignments.json').write_text(json.dumps({'alignments': [{'agent': 'B'}]}))
        def execute(settings):
            server = json.loads((settings / 'map_server.json').read_text())
            self.assertFalse(server['map_server']['enable_map_updater'])
            return native
        with patch('session_align.backends.execute_openlmm', side_effect=execute):
            results, _ = backends.openlmm(self.paths, None, self.root / 'merge-native', {})
        self.assertEqual([ok for ok, _, _ in results], [True, True])


if __name__ == '__main__':
    unittest.main()
