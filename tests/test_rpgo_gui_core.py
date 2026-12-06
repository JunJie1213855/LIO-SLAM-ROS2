"""Exact projected pose selection and immutable offline GUI job snapshots."""
from pathlib import Path
import copy
import json
import subprocess
import unittest
import numpy as np
import yaml
from tests import test_session_recheck as fixture_module
BINARY = fixture_module.BINARY
from tools.rpgo_gui_core import inspect_session, projected_indices, apply_selection, load_profiles, prepare_job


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
        self.assertEqual(descriptor['sc_num_rings'],2)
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

    def test_empty_selection_and_source_output_are_rejected(self):
        with self.assertRaisesRegex(ValueError,'Select at least'):
            prepare_job(self.info, [], self.profiles,self.fixture.root/'jobs',BINARY)
        with self.assertRaisesRegex(ValueError,'outside'):
            prepare_job(self.info, [0],self.profiles,self.fixture.session/'jobs',BINARY)
        self.assertFalse((self.fixture.session/'jobs').exists())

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
        self.profiles['registration']['enable_teaserpp']=True
        self.profiles['registration']['fpfh_normal_radius_m']=3
        self.profiles['registration']['fpfh_feature_radius_m']=2
        with self.assertRaisesRegex(ValueError,'FPFH radius'):
            prepare_job(self.info,[0],self.profiles,self.fixture.root/'jobs',BINARY)
        self.assertFalse((self.fixture.root/'jobs').exists())

    def test_disabled_teaser_ignores_its_unused_thresholds(self):
        self.profiles['registration'].update(enable_teaserpp=False, fpfh_normal_radius_m=3,
                                             fpfh_feature_radius_m=2)
        run, _ = prepare_job(self.info,[0],self.profiles,self.fixture.root/'jobs',BINARY,False)
        self.assertTrue((run/'query_ids.txt').is_file())


if __name__ == '__main__':
    unittest.main()
