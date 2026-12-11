"""Merged graph export must preserve factors and remain usable by the next merge."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/Lifelong/SessionAlign'))
from session_align.layout import export_session, graph_file, timestamp_ranges
from session_align.posegraph import repair_merged_graph, write_session_graph


class MergedGraphTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.entries = {}
        self.edge_values = '0.9 0 0 0 0 0 1 ' + ' '.join(str(i+1) for i in range(21))
        for name, x, time in [('A',0,10),('B',10,1)]:
            source = self.root/name; (source/'Scans').mkdir(parents=True)
            poses = np.tile(np.eye(4),(2,1,1)); poses[:,0,3] = [x,x+1]
            track = poses[:,:3].reshape(2,12)
            np.savetxt(source/'optimized_poses.txt',track)
            np.savetxt(source/'odom_poses.txt',track)
            np.savetxt(source/'times.txt',[time,time+1])
            (source/'session.yaml').write_text('version: 1\nkeyframes: 2\n')
            for i in range(2): (source/'Scans'/f'{i:06d}.pcd').write_text('scan')
            (source/'posegraph.g2o').write_text(
                'VERTEX_SE3:QUAT 0 0 0 0 0 0 0 1\nVERTEX_SE3:QUAT 1 1 0 0 0 0 0 1\n'
                'EDGE_SE3:QUAT 0 1 '+self.edge_values+'\n')
            self.entries[name] = dict(session_dir=str(source),keyframes=2,aligned=True,trajectory=track)
        self.diagnostics = self.root/'diagnostics'; self.diagnostics.mkdir()

    def csv(self, measured=True):
        fields=['query_session','central_kf','query_kf','verified','inlier']
        row=dict(query_session='B',central_kf=0,query_kf=1,verified=1,inlier=1)
        if measured:
            values=dict(tx=10.5,ty=0,tz=0,qx=0,qy=0,qz=0,qw=1)
            fields.extend(values); row.update(values)
        with (self.diagnostics/'inter_session_loops.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerow(row)

    def test_export_session_preserves_measurements_and_new_graph_name(self):
        self.csv()
        result=self.root/'merged';result.mkdir()
        with patch('session_align.layout.make_map'):
            export_session(result,self.entries,'solid','A',diagnostics=self.diagnostics)
        graph=(result/'posegraph.g2o').read_text()
        self.assertIn('EDGE_SE3:QUAT 0 1 '+self.edge_values,graph)
        self.assertIn('EDGE_SE3:QUAT 2 3 '+self.edge_values,graph)
        self.assertIn('EDGE_SE3:QUAT 0 3 10.5 ',graph)
        self.assertNotIn('EDGE_SE3:QUAT 1 2 ',graph)
        self.assertEqual(sum(x.startswith('VERTEX_') for x in graph.splitlines()),4)
        self.assertEqual(graph_file(result).name,'posegraph.g2o')
        self.assertFalse((result/'singlesession_posegraph.g2o').exists())
        self.assertEqual(timestamp_ranges(result,4),[(0,2),(2,4)])
        # The next merge must keep the previous merged graph edges intact.
        later=self.root/'later';later.mkdir()
        track=np.loadtxt(result/'optimized_poses.txt')
        stats=write_session_graph(later,{'AB':dict(session_dir=str(result),keyframes=4,aligned=True,trajectory=track)},'AB')
        self.assertEqual(stats['source_edges'],3)
        self.assertIn('EDGE_SE3:QUAT 0 3 10.5 ',(later/'posegraph.g2o').read_text())

    def test_repair_old_diagnostics_marks_reconstructed_factors(self):
        self.csv(measured=False)
        result=self.root/'merged';result.mkdir()
        with patch('session_align.layout.make_map'):
            export_session(result,self.entries,'solid','A',diagnostics=self.diagnostics)
        (result/'posegraph.g2o').unlink()
        (result/'diagnostics').symlink_to(self.diagnostics,target_is_directory=True)
        before=(result/'optimized_poses.txt').read_bytes()
        stats=repair_merged_graph(result)
        self.assertEqual(stats['reconstructed_inter_session_edges'],1)
        self.assertIn('EDGE_SE3:QUAT 0 3 11 ',(result/'posegraph.g2o').read_text())
        self.assertEqual((result/'optimized_poses.txt').read_bytes(),before)
        with self.assertRaises(ValueError): repair_merged_graph(result)

    def test_legacy_name_accepted_but_standard_preferred(self):
        source=self.root/'A'
        (source/'posegraph.g2o').rename(source/'singlesession_posegraph.g2o')
        self.assertEqual(graph_file(source).name,'singlesession_posegraph.g2o')
        (source/'posegraph.g2o').touch()
        self.assertEqual(graph_file(source).name,'posegraph.g2o')


if __name__ == '__main__':
    unittest.main()
