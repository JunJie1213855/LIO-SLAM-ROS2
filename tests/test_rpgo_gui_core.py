"""Exact projected pose selection and immutable offline GUI job snapshots."""
from pathlib import Path
import copy
import json
import shutil
import subprocess
import unittest
import numpy as np
import yaml
from tests import test_session_recheck as fixture_module
BINARY = fixture_module.BINARY
from tools.core.rpgo_gui_core import (apply_selection, find_previous_result, inspect_session, load_profiles,
                                      lock_result, prepare_job, projected_indices, publish_result)


class ProjectedSelectionTest(unittest.TestCase):
    def test_rectangle_coordinates_clip_and_reversed_drag(self):
        positions = np.array([[-.5,.5,0], [.5,-.5,0], [2,0,0], [0,0,2]])
        ids = projected_indices(positions, np.eye(4), 100, 100, (10,10,40,40))
        np.testing.assert_array_equal(ids, [0])
        reverse = projected_indices(positions, np.eye(4), 100, 100, (40,40,10,10))
        np.testing.assert_array_equal(ids, reverse)
        np.testing.assert_array_equal(projected_indices(positions, np.eye(4), 100,100,(0,0,100,100)), [0,1])
        matrix = np.eye(4); matrix[3] = [0,0,-1,0]
        self.assertEqual(len(projected_indices(np.array([[0,0,1]]), matrix,100,100,(0,0,100,100))),0)

    def test_multiple_boxes_add_remove_replace_without_filling_gaps(self):
        selected = apply_selection({2,3}, [100,101], 'Add', 200)
        self.assertEqual(selected, {2,3,100,101})
        self.assertEqual(apply_selection(selected,[3,100], 'Remove',200), {2,101})
        self.assertEqual(apply_selection(selected,[6,-1,300], 'Replace',200), {6})
        self.assertEqual(apply_selection(selected,[], 'Replace',200), set())


@unittest.skipUnless(BINARY.is_file(), 'Build current offline backend first')
class GUIJobTest(unittest.TestCase):
    def test_legacy_merged_correction_is_not_reused(self):
        import shutil
        output_root=self.fixture.root/'history'
        run=output_root/'run_legacy';previous=run/'result'
        shutil.copytree(self.info.path,previous)
        manifest=yaml.safe_load((previous/'session.yaml').read_text())
        manifest['source_sessions']={'source':{'aligned':True}}
        (previous/'session.yaml').write_text(yaml.safe_dump(manifest))
        (previous/'summary.yaml').write_text('new_final_selected_loops: 0\n')
        (run/'job.json').write_text(json.dumps({'session':str(self.info.path)}))
        self.assertIsNone(find_previous_result(self.info.path,output_root))
        with self.assertRaisesRegex(ValueError,'legacy graph recovery'):
            prepare_job(self.info,[0],self.profiles,self.fixture.root/'jobs',BINARY,False,
                        previous_result=previous)
        (previous/'summary.yaml').write_text('graph_restore_policy: saved_edges_multitrack\n')
        self.assertEqual(find_previous_result(self.info.path,output_root),previous)

    def setUp(self):
        self.fixture = fixture_module.SessionRecheckTest('test_refuse_existing_output_or_writing_inside_source')
        self.fixture.setUp(); self.addCleanup(self.fixture.doCleanups)
        self.info = inspect_session(self.fixture.session)
        self.profiles = load_profiles(self.fixture.config)

    def test_snapshot_keeps_exact_ids_geometry_and_config_unchanged(self):
        before = copy.deepcopy(self.profiles)
        run, command = prepare_job(self.info, [2,0,2], self.profiles, self.fixture.root/'jobs', BINARY, False)
        self.assertEqual((run/'query_ids.txt').read_text(), '0\n2\n')
        self.assertIn('--query-ids', command)
        self.assertNotIn('--query-begin', command)
        self.assertEqual(self.profiles, before)
        descriptor = yaml.safe_load((run/'config/descriptor/nclt.yaml').read_text())['loop_backend_node']['ros__parameters']
        self.assertEqual(descriptor['solid_num_range'],2)
        self.assertFalse((run/'result').exists())
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        report = yaml.safe_load((run/'result/summary.yaml').read_text())
        self.assertEqual(report['query_ids'],[0,2])
        self.assertEqual(report['query_count'],2)
        self.assertNotIn('query=1',result.stdout)
        self.assertEqual(json.loads((run/'job.json').read_text())['query_ids'],[0,2])
        (run/'optimized_map.pcd').touch()
        session = inspect_session(run/'result')
        self.assertIsNone(session.map_path)
        self.assertEqual(len(session.poses), 3)
        self.assertEqual(find_previous_result(self.info.path, run.parent), run/'result')

    def test_inspection_requires_the_session_directory_and_its_own_map(self):
        session = self.fixture.root/'recording'/'session'
        shutil.copytree(self.info.path, session)
        (session.parent/'optimized_map.pcd').touch()
        with self.assertRaisesRegex(ValueError, 'Missing Session file: session.yaml'):
            inspect_session(session.parent)
        self.assertIsNone(inspect_session(session).map_path)
        (session/'optimized_map.pcd').touch()
        self.assertEqual(inspect_session(session).map_path, session/'optimized_map.pcd')

    def test_empty_selection_and_source_output_are_rejected(self):
        with self.assertRaisesRegex(ValueError,'Select at least'):
            prepare_job(self.info, [], self.profiles,self.fixture.root/'jobs',BINARY)
        with self.assertRaisesRegex(ValueError,'outside'):
            prepare_job(self.info, [0],self.profiles,self.fixture.session/'jobs',BINARY)
        self.assertFalse((self.fixture.session/'jobs').exists())

    def test_next_round_uses_previous_graph_after_replacing_query_selection(self):
        previous = self.fixture.root/'previous'/'result'
        shutil.copytree(self.info.path, previous)
        (previous/'summary.yaml').write_text('new_final_selected_loops: 1\n')
        graph = previous/'posegraph.g2o'
        information = ' '.join('1' if r == c else '0' for r in range(6) for c in range(r, 6))
        with graph.open('a') as stream:
            stream.write(f'EDGE_SE3:QUAT 0 2 2 0 0 0 0 0 1 {information}\n')
        (previous/'optimized_map.pcd').write_bytes(b'old exported map')
        scan = previous/'Scans/000000.pcd'
        scan_inode = scan.stat().st_ino

        run, command = prepare_job(self.info, [1], self.profiles, self.fixture.root/'jobs',
                                   BINARY, False, previous_result=previous)
        self.assertEqual((run/'query_ids.txt').read_text(), '1\n')
        self.assertEqual(command[command.index('--session') + 1], str(previous))
        job = json.loads((run/'job.json').read_text())
        self.assertEqual(job['session'], str(previous))
        self.assertEqual(job['result'], str(previous))
        self.assertIn('--incremental-output', command)
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        staged = Path(command[command.index('--output') + 1])
        self.assertFalse((staged/'Scans').exists())
        self.assertEqual((previous/'optimized_map.pcd').read_bytes(), b'old exported map')
        with lock_result(previous):
            with self.assertRaisesRegex(ValueError, 'Another correction'):
                with lock_result(previous):
                    self.fail('Competing writer acquired the result lock')
            publish_result(staged, previous)
        shutil.rmtree(staged)
        report = yaml.safe_load((previous/'summary.yaml').read_text())
        self.assertEqual(report['existing_loop_measurements'], 1)
        self.assertEqual(report['original_loops_retained_final'], 1)
        self.assertIn('EDGE_SE3:QUAT 0 2 ', graph.read_text())
        self.assertNotIn('EDGE_SE3:QUAT 0 2 ', (self.info.path/graph.name).read_text())
        self.assertFalse((run/'result').exists())
        self.assertEqual(scan.stat().st_ino, scan_inode)
        self.assertIsNone(inspect_session(previous).map_path)

        staged.mkdir()
        (staged/'recheck.incomplete').touch()
        with self.assertRaisesRegex(ValueError, 'Backend did not finalize'):
            publish_result(staged, previous)
        self.assertEqual(scan.stat().st_ino, scan_inode)
        self.assertIn('EDGE_SE3:QUAT 0 2 ', graph.read_text())

        (previous/'recheck.incomplete').touch()
        with self.assertRaisesRegex(ValueError, 'Previous correction result is not finalized'):
            prepare_job(self.info, [1], self.profiles, self.fixture.root/'jobs', BINARY,
                        previous_result=previous)

    def test_empty_native_id_file_never_falls_back_to_all_queries(self):
        ids=self.fixture.root/'empty_ids.txt';ids.write_text('')
        out=self.fixture.root/'empty_result'
        command=[str(BINARY),'--session',str(self.fixture.session),'--output',str(out),
                 '--config-root',str(self.fixture.config),'--query-ids',str(ids)]
        result=subprocess.run(command,capture_output=True,text=True,timeout=30)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('Query ID list is empty',result.stderr)
        self.assertFalse(out.exists())

    def test_incompatible_thresholds_do_not_write_run(self):
        self.profiles['registration']['coarse_registration_method'] = 'kiss_matcher'
        self.profiles['registration']['coarse_min_inliers']=6
        self.profiles['registration']['kiss_matcher_max_correspondences']=3
        with self.assertRaisesRegex(ValueError,'correspondence cap'):
            prepare_job(self.info,[0],self.profiles,self.fixture.root/'jobs',BINARY)
        self.assertFalse((self.fixture.root/'jobs').exists())

    def test_disabled_coarse_registration_ignores_its_unused_thresholds(self):
        self.profiles['registration'].update(coarse_registration_method='none', kiss_matcher_voxel_size_m=0.0)
        run, _ = prepare_job(self.info,[0],self.profiles,self.fixture.root/'jobs',BINARY,False)
        self.assertTrue((run/'query_ids.txt').is_file())


if __name__ == '__main__':
    unittest.main()
