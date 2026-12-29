"""Offline Session correction: preserve inputs and reject incompatible caches."""
import csv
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
        for name in ['Scans', 'SOLiDs']:
            (self.session / name).mkdir(parents=True)
        for name in ['backend', 'registration', 'descriptor', 'adapter']:
            (self.config / name).mkdir(parents=True)
        configs = {
            'backend/nclt.yaml': {},
            'registration/nclt.yaml': {'coarse_registration_method': 'none'},
            'descriptor/nclt.yaml': {'descriptor': 'solid', 'solid_num_range': 2,
                'solid_num_angle': 2, 'solid_num_height': 2, 'solid_fov_up': 60.,
                'solid_fov_down': -60., 'solid_min_range': 0., 'solid_max_range': 10.,
                'solid_voxel_size': 0.},
            'adapter/nclt.yaml': {'body_from_sensor': [0.] * 6},
        }
        for name, params in configs.items():
            (self.config / name).write_text(yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))
        manifest = {'keyframes': 3, 'scan_frame': 'sensor', 'descriptor_frame': 'sensor',
                    'pose_convention': 'parent_from_sensor', 'loop_descriptor': 'solid',
                    'solid': {'num_range': 2, 'num_angle': 2, 'num_height': 2, 'fov_up': 60.,
                              'fov_down': -60., 'min_range': 0., 'max_range': 10., 'voxel_size': 0.}}
        (self.session / 'session.yaml').write_text(yaml.safe_dump(manifest))
        poses = '\n'.join(f'1 0 0 {i} 0 1 0 0 0 0 1 0' for i in range(3)) + '\n'
        for name in ['odom_poses.txt', 'optimized_poses.txt']:
            (self.session / name).write_text(poses)
        (self.session / 'times.txt').write_text('0.000000000\n1.000000000\n2.000000000\n')
        graph = [f'VERTEX_SE3:QUAT {i} {i} 0 0 0 0 0 1' for i in range(3)]
        info = ' '.join('1' if r == c else '0' for r in range(6) for c in range(r, 6))
        graph += [f'EDGE_SE3:QUAT {i} {i+1} 1 0 0 0 0 0 1 {info}' for i in range(2)]
        (self.session / 'posegraph.g2o').write_text('\n'.join(graph) + '\n')
        payload = b''.join(struct.pack('<ffff', k * .5, k % 2, 0, 10 + k) for k in range(20))
        header = b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 20\nHEIGHT 1\nPOINTS 20\nDATA binary\n'
        for i in range(3):
            (self.session / 'Scans' / f'{i:06d}.pcd').write_bytes(header + payload)
            (self.session / 'SOLiDs' / f'{i:06d}.txt').write_text('1 0\n1 0\n')

    def run_tool(self, output, *extra, query=0):
        return subprocess.run([str(BINARY), '--session', str(self.session), '--output', str(output),
                               '--config-root', str(self.config), '--query-begin', str(query),
                               '--query-end', str(query),
                               *extra], capture_output=True, text=True, timeout=30)

    def test_pybind_reuses_graph_descriptors_and_scans_across_published_runs(self):
        import numpy as np
        from tools.core.rpgo_gui_core import load_offline_binding, publish_result

        try:
            binding = load_offline_binding()
        except ImportError as exc:
            self.skipTest(str(exc))
        resident = binding.OfflineSession()
        result = self.root / 'published'
        query_ids = self.root / 'query_ids.txt'
        query_ids.write_text('2\n')
        logs = []

        def run(source, output, incremental=False, cancel=lambda: False):
            options = {'--session': str(source), '--output': str(output),
                       '--config-root': str(self.config), '--query-ids': str(query_ids)}
            return resident.run(options, False, incremental, logs.append, cancel)

        first = run(self.session, result)
        self.assertEqual(first.shape, (3, 3, 4))
        resident.commit(str(result))
        staged = self.root / 'staged'
        second = run(result, staged, incremental=True)
        report = yaml.safe_load((staged / 'summary.yaml').read_text())
        self.assertTrue(report['reused_optimizer'])
        self.assertTrue(report['reused_descriptors'])
        self.assertGreater(report['scan_cache_hits'], 0)
        np.testing.assert_allclose(first, second)
        publish_result(staged, result)
        resident.commit(str(result))

        # Cancel after the result directory has been staged. A retry must
        # restore the last published graph and can still reuse Session caches.
        published = (result / 'posegraph.g2o').read_bytes()
        aborted = self.root / 'aborted'
        logs.clear()
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            run(result, aborted, incremental=True,
                cancel=lambda: any(line.startswith('Progress ') for line in logs))
        self.assertTrue((aborted / 'session.incomplete').exists())
        self.assertEqual((result / 'posegraph.g2o').read_bytes(), published)
        retry = self.root / 'retry'
        run(result, retry, incremental=True)
        report = yaml.safe_load((retry / 'summary.yaml').read_text())
        self.assertFalse(report['reused_optimizer'])
        self.assertTrue(report['reused_descriptors'])
        publish_result(retry, result)
        resident.commit(str(result))

        # A graph setting invalidates the solver without invalidating scans
        # or descriptors. Registration/search changes leave the solver intact.
        backend = self.config / 'backend/nclt.yaml'
        for index, params in enumerate(({'loop_candidate_radius_m': 99.},
                                        {'enable_pcm': False})):
            backend.write_text(yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))
            output = self.root / f'settings-{index}'
            run(result, output, incremental=True)
            report = yaml.safe_load((output / 'summary.yaml').read_text())
            self.assertEqual(report['reused_optimizer'], index == 0)
            self.assertTrue(report['reused_descriptors'])
            self.assertGreater(report['scan_cache_hits'], 0)
            publish_result(output, result)
            resident.commit(str(result))

    def test_resident_graph_keeps_a_new_loop_without_reading_saved_state_again(self):
        import numpy as np
        from tools.core.rpgo_gui_core import load_offline_binding

        try:
            binding = load_offline_binding()
        except ImportError as exc:
            self.skipTest(str(exc))
        rng = np.random.default_rng(47)
        xyz = rng.uniform(-5., 5., (1500, 4))
        xyz[:500, 0] = 2.
        xyz[500:1000, 1] = -2.
        xyz[1000:, 2] = 0.
        header = (b'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                  b'WIDTH 1500\nHEIGHT 1\nPOINTS 1500\nDATA binary\n')
        for scan in (self.session / 'Scans').glob('*.pcd'):
            scan.write_bytes(header + xyz.astype('<f4').tobytes())
        for name in ('optimized_poses.txt', 'odom_poses.txt'):
            (self.session / name).write_text('1 0 0 0 0 1 0 0 0 0 1 0\n' * 3)
        graph_path = self.session / 'posegraph.g2o'
        graph_path.write_text('\n'.join(' '.join(line.split()[:3] + ['0'] + line.split()[4:])
                                        if line.startswith('EDGE') else
                                        ' '.join(line.split()[:2] + ['0'] + line.split()[3:])
                                        for line in graph_path.read_text().splitlines()) + '\n')
        registration = self.config / 'registration/nclt.yaml'
        registration.write_text(yaml.safe_dump({'loop_backend_node': {'ros__parameters': {
            'registration_submap_max_keyframes': 1, 'gicp_max_correspondence_distance_m': 1.0,
            'registration_num_threads': 1, 'coarse_registration_method': 'none'}}}))
        resident = binding.OfflineSession()
        first, second = self.root / 'first', self.root / 'second'
        args = {'--session': str(self.session), '--output': str(first), '--config-root': str(self.config),
                '--query-begin': '2', '--query-end': '2'}
        log = []
        resident.run(args, False, False, log.append, lambda: False)
        report = yaml.safe_load((first / 'summary.yaml').read_text())
        self.assertEqual(report['new_final_selected_loops'], 1, '\n'.join(log))
        resident.commit(str(first))
        # After publishing, the static descriptor files must be served from
        # memory. The selected loop must also already be present in the graph.
        for descriptor in (first / 'SOLiDs').glob('*'):
            descriptor.unlink()
        args.update({'--session': str(first), '--output': str(second)})
        resident.run(args, False, True, log.append, lambda: False)
        report = yaml.safe_load((second / 'summary.yaml').read_text())
        self.assertTrue(report['reused_optimizer'])
        self.assertEqual(report['query_outcomes'], {'existing_loops_only': 1})
        self.assertEqual(report['final_active_loops'], 1)

    def test_query_diagnostics_report_which_retrieval_gate_removed_history(self):
        result = self.run_tool(self.root / 'time', query=0)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('QueryStatus query=0 reason=no_history', result.stdout)

        params = {'loop_min_time_separation_s': 0., 'loop_candidate_radius_m': 1.}
        (self.config / 'backend/nclt.yaml').write_text(
            yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))
        output = self.root / 'radius'
        result = self.run_tool(output, query=2)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('QueryStatus query=2 reason=outside_optimized_radius', result.stdout)
        report = yaml.safe_load((output / 'summary.yaml').read_text())
        self.assertEqual(report['query_outcomes'], {'outside_optimized_radius': 1})
        self.assertEqual(report['attempted_candidates'], 0)

    def test_merged_saved_graph_keeps_edges_and_independent_odometry_tracks(self):
        import shutil
        meta=yaml.safe_load((self.session/'session.yaml').read_text())
        meta['keyframes']=4
        meta['source_sessions']={
            'A':dict(session_dir=str(self.root/'A'),keyframes=2,aligned=True,first_keyframe=0),
            'B':dict(session_dir=str(self.root/'B'),keyframes=2,aligned=True,first_keyframe=2)}
        (self.session/'session.yaml').write_text(yaml.safe_dump(meta,sort_keys=False))
        for folder,extension in [('Scans','pcd'),('SOLiDs','txt')]:
            shutil.copyfile(self.session/folder/f'000002.{extension}',self.session/folder/f'000003.{extension}')
        for filename,positions in [('odom_poses.txt',[0,1,0,1]),('optimized_poses.txt',[0,1,10,11])]:
            (self.session/filename).write_text(''.join(f'1 0 0 {x} 0 1 0 0 0 0 1 0\n' for x in positions))
        (self.session/'times.txt').write_text('0\n1\n0\n1\n')
        info=' '.join(str(20+i) if i==j else '0' for i in range(6) for j in range(i,6))
        original_edges=[f'EDGE_SE3:QUAT 0 1 1 0 0 0 0 0 1 {info}',
                        f'EDGE_SE3:QUAT 2 3 1 0 0 0 0 0 1 {info}',
                        f'EDGE_SE3:QUAT 0 2 10 0 0 0 0 0 1 {info}']
        vertices=[f'VERTEX_SE3:QUAT {i} {x} 0 0 0 0 0 1' for i,x in enumerate([0,1,10,11])]
        (self.session/'posegraph.g2o').write_text('\n'.join(vertices+original_edges)+'\n')
        for pcm in (False,True):
            with self.subTest(pcm=pcm):
                (self.config/'backend/nclt.yaml').write_text(yaml.safe_dump({
                    'loop_backend_node':{'ros__parameters':{'enable_pcm':pcm}}}))
                output=self.root/('merged_pcm' if pcm else 'merged_isam')
                result=self.run_tool(output,query=0)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                report=yaml.safe_load((output/'summary.yaml').read_text())
                self.assertEqual(report['source_tracks'],2)
                self.assertEqual(report['restored_odometry_edges'],2)
                self.assertEqual(report['synthetic_boundary_edges'],0)
                self.assertEqual(report['graph_restore_policy'],'saved_edges_multitrack')
                edges=[line for line in (output/'posegraph.g2o').read_text().splitlines() if line.startswith('EDGE_')]
                self.assertEqual(set(edges),set(original_edges))
                poses=[list(map(float,line.split())) for line in (output/'optimized_poses.txt').read_text().splitlines()]
                self.assertAlmostEqual(poses[2][3],10,places=5)

    def test_pcm_can_be_enabled_or_disabled_for_offline_only(self):
        for enabled, configured, expected in [(False,'kimera_pcm','isam2'),(True,'isam2','kimera_pcm')]:
            with self.subTest(enabled=enabled):
                (self.config/'backend/nclt.yaml').write_text(yaml.safe_dump({
                    'loop_backend_node': {'ros__parameters': {'enable_pcm':enabled,'graph_solver':configured}}}))
                output=self.root/('pcm_on' if enabled else 'pcm_off')
                result=self.run_tool(output,query=0)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                self.assertEqual(yaml.safe_load((output/'summary.yaml').read_text())['pcm_enabled'],enabled)
                self.assertEqual(yaml.safe_load((output/'session.yaml').read_text())['graph_solver'],expected)

    def test_offline_accepts_backwards_and_equal_times_without_time_filters(self):
        (self.config/'backend/nclt.yaml').write_text(yaml.safe_dump({
            'loop_backend_node': {'ros__parameters': {'loop_min_time_separation_s': 1000000.}}}))
        (self.config/'registration/nclt.yaml').write_text(yaml.safe_dump({
            'loop_backend_node': {'ros__parameters': {'coarse_registration_method': 'none',
                'registration_submap_max_duration_s': .000001, 'registration_submap_max_keyframes': 2,
                'registration_min_points': 100}}}))
        for label, stamps in [('backwards','2.0\n1.0\n0.0\n'),('equal','5.0\n5.0\n5.0\n')]:
            with self.subTest(label=label):
                path=self.session/'times.txt';path.write_text(stamps)
                output=self.root/label
                result=self.run_tool(output,query=2)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                report=yaml.safe_load((output/'summary.yaml').read_text())
                self.assertEqual(report['attempted_candidates'],1)
                self.assertFalse(report['time_filter_enabled'])
                self.assertFalse(report['submap_time_limit_enabled'])
                self.assertEqual(report['timestamp_policy'],'record_only')
                self.assertEqual((output/'times.txt').read_text(),stamps)

    def test_optimized_poses_find_candidates_while_odom_defines_adjacent_edges(self):
        saved = self.session / 'optimized_poses.txt'
        saved.write_text(saved.read_text().replace('1 0 0 2 ', '1 0 0 0.5 '))
        profiles = {
            'backend/nclt.yaml': {'loop_min_time_separation_s': 0., 'loop_candidate_radius_m': 1.},
            'registration/nclt.yaml': {'coarse_registration_method': 'none',
                                       'registration_submap_max_keyframes': 1,
                                       'registration_min_points': 100},
        }
        for filename, params in profiles.items():
            (self.config / filename).write_text(
                yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))

        output = self.root / 'recheck'
        result = self.run_tool(output, query=2)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        report = yaml.safe_load((output / 'summary.yaml').read_text())
        self.assertEqual(report['candidate_pose_source'], 'optimized_poses.txt')
        self.assertEqual(report['attempted_candidates'], 1)
        self.assertEqual(report['query_outcomes'], {'registration_rejected': 1})
        candidates = (output / 'candidates.csv').read_text().splitlines()
        self.assertEqual(candidates[1].split(',')[:2], ['0', '2'])
        edges = [line.split()[1:6] for line in (output / 'posegraph.g2o').read_text().splitlines()
                 if line.startswith('EDGE_SE3:QUAT')]
        self.assertEqual(edges, [['0', '1', '1', '0', '0'], ['1', '2', '1', '0', '0']])

    def test_coarse_rejection_reports_only_the_coarse_stage(self):
        capabilities = yaml.safe_load(subprocess.check_output(
            [str(BINARY), '--capabilities'], text=True, timeout=10))
        if not capabilities.get('kiss_matcher'):
            self.skipTest('Build with KISS-Matcher first')

        profiles = {
            'backend/nclt.yaml': {'loop_min_time_separation_s': 0., 'loop_candidate_radius_m': 10.},
            'registration/nclt.yaml': {'registration_submap_max_keyframes': 1,
                                       'registration_min_points': 100},
        }
        for filename, params in profiles.items():
            (self.config / filename).write_text(
                yaml.safe_dump({'loop_backend_node': {'ros__parameters': params}}))

        method = 'kiss_matcher'
        output = self.root / method
        result = self.run_tool(output, '--coarse-registration-method', method, query=2)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('Query 2 <- 0 few_points graph=not_selected', result.stdout)
        report = yaml.safe_load((output / 'summary.yaml').read_text())
        self.assertEqual(report['coarse_registration_method'], method)
        with (output / 'candidates.csv').open() as report:
            row, = csv.DictReader(report)
        self.assertEqual(row['coarse_stage'], 'few_points')
        self.assertEqual(row['fine_stage'], '')
        self.assertEqual(row['source_overlap'], '')
        self.assertEqual(row['current_overlap'], '')

    def test_saved_descriptors_map_export_and_original_inputs_unchanged(self):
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
        for directory in ('Scans', 'SOLiDs'):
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
        graph = self.session / 'posegraph.g2o'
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
        with (output / 'timing/timing.csv').open() as records:
            restored, = [row for row in csv.DictReader(records) if row['stage'] == 'pgo_restore']
        self.assertEqual(restored['sequence_id'], '2')
        self.assertEqual(restored['timestamp_ns'], '2000000000')
        self.assertEqual(restored['historical_id'], '0')
        self.assertEqual(restored['loop_count'], '1')
        self.assertEqual(restored['active_loop_count'], '1')
        with (output / 'timing/timing_summary.csv').open() as records:
            stages = {row['stage']: row for row in csv.DictReader(records)}
        self.assertEqual(stages['pgo_restore']['count'], '1')
        self.assertAlmostEqual(float(stages['pgo_restore']['mean_ms']), float(restored['duration_ms']))
        written = (output / 'posegraph.g2o').read_text()
        self.assertEqual(written.count('EDGE_SE3:QUAT 0 2 '), 1)
        self.assertEqual(graph.read_text(), original)
        self.assertFalse((output / 'optimized_map.pcd').exists())
        self.assertFalse((output / 'SCs').exists())
        self.assertFalse((output / 'SCDs').exists())
        replay = self.root / 'recheck_again'
        result = subprocess.run([str(BINARY), '--session', str(output), '--output', str(replay),
                                 '--config-root', str(self.config), '--query-end', '0'],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue((replay / 'session.yaml').is_file())

    def test_reject_conflicting_measurement_or_information_for_same_endpoint_pair(self):
        graph = self.session / 'posegraph.g2o'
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
        manifest['solid']['num_range'] = 3
        (self.session / 'session.yaml').write_text(yaml.safe_dump(manifest))
        result = self.run_tool(output)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('geometry mismatch', result.stderr)
        self.assertFalse(output.exists())


if __name__ == '__main__':
    unittest.main()
