import csv
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

BINARY = pathlib.Path(sys.argv.pop(1)).resolve()
CONFIG = pathlib.Path(sys.argv.pop(1)).resolve()


class SessionTest(unittest.TestCase):
    def test_pipeline(self):
        with tempfile.TemporaryDirectory(prefix='uni-ba-session-') as directory:
            root = pathlib.Path(directory)
            session = root / 'input'
            scans = session / 'Scans'
            scans.mkdir(parents=True)
            world = []
            for x in range(-7, 8):
                for y in range(-7, 8):
                    world.extend([(x * .12, y * .12, 0),
                                  (0, x * .12, y * .12),
                                  (x * .12, 0, y * .12)])
            poses = []
            count = 13
            for frame in range(count):
                t = [.03 * frame, .01 if frame else 0, -.01 if frame else 0]
                poses.append(f'1 0 0 {t[0]} 0 1 0 {t[1]} 0 0 1 {t[2]}\n')
                points = [(x-.03*frame, y, z, 42) for x, y, z in world]
                header = ('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                          'TYPE F F F F\nCOUNT 1 1 1 1\n'
                          f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n')
                (scans / f'{frame:06}.pcd').write_text(
                    header + ''.join(' '.join(map(str, p)) + '\n' for p in points))
            (session / 'optimized_poses.txt').write_text(''.join(poses))
            information = ' '.join('100' if i == j else '0'
                                   for i in range(6) for j in range(i, 6))
            graph = root / 'graph.txt'
            graph.write_text(''.join(
                f'ODOM {i} {i+1} .03 0 0 0 0 0 1 {information}\n' for i in range(count-1))
                + f'LOOP 0 {count-1} {.03*(count-1)} 0 0 0 0 0 1 {information}\n')

            def execute(output, mode, *extra):
                return subprocess.run([
                    str(BINARY), '--ros-args', '--params-file', str(CONFIG / f'{mode}.yaml'),
                    '-p', f'session_dir:={session}', '-p', f'output_dir:={output}',
                    '-p', f'profile_csv:={root / (mode+".csv")}',
                    '-p', 'solver.max_outer_iterations:=2',
                    '-p', 'hba.window_size:=5', '-p', 'hba.stride:=3',
                    *extra], capture_output=True, text=True, timeout=90)

            for mode in ['balm', 'hba', 'ada_hba']:
                output = root / mode
                completed = execute(output, mode, '-p', f'graph_file:={graph}',
                                    '-p', 'factors.odometry_enabled:=true',
                                    '-p', 'factors.loop_enabled:=true')
                self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
                if mode == 'hba':
                    self.assertIn('hierarchical optimization complete; propagated poses=', completed.stderr)
                    self.assertNotIn('final original-frame joint refinement', completed.stderr)
                with (root / (mode+'.csv')).open() as stream:
                    profile = list(csv.reader(stream))
                self.assertTrue(all(len(row)==12 for row in profile))
                self.assertEqual(profile[0][4], 'monotonic_s')
                rows = (output / 'optimized_poses.txt').read_text().splitlines()
                self.assertEqual(len(rows), count)
                last = list(map(float, rows[-1].split()))
                self.assertLess(abs(last[3] - .03*(count-1)), .01, mode)
                self.assertLess(abs(last[7]), .01, mode)
                if mode in ('hba', 'ada_hba'):
                    hierarchy = json.loads((output / 'hierarchy/regions.json').read_text())
                    self.assertEqual(hierarchy['coordinate_frame'], 'map')
                    for level in {region['level'] for region in hierarchy['regions']}:
                        ids = [frame for region in hierarchy['regions'] if region['level'] == level
                               for frame in region['frames']]
                        self.assertEqual(sorted(ids), list(range(count)))
                    for region in hierarchy['regions']:
                        self.assertTrue((output / 'hierarchy' / region['cloud']).is_file())
                        if region['parent'] >= 0:
                            parent = hierarchy['regions'][region['parent']]
                            self.assertTrue(set(region['frames']).issubset(parent['frames']))
                self.assertTrue((output / 'Scans').is_symlink())
                self.assertFalse((output / '.ba_incomplete').exists())
                self.assertTrue((output / 'resolved.yaml').exists())
                with (output / 'optimized_map.pcd').open('rb') as stream:
                    header = b''
                    while b'DATA binary\n' not in header:
                        header += stream.readline()
                    self.assertIn(f'{len(world)*count}'.encode(), header)
                    self.assertEqual(len(stream.read()), len(world)*count*16)
            # 显式开启的全局收尾仍应保留原有行为。
            global_pass = execute(root / 'global_pass', 'hba', '-p', f'graph_file:={graph}',
                                  '-p', 'hba.final_global_ba:=true')
            self.assertEqual(global_pass.returncode, 0, global_pass.stdout + global_pass.stderr)
            self.assertIn('final original-frame joint refinement', global_pass.stderr)
            bad_graph = root / 'bad_graph.txt'
            bad_graph.write_text(graph.read_text() + graph.read_text().splitlines()[0] + '\n')
            malformed = execute(root / 'malformed', 'balm', '-p', f'graph_file:={bad_graph}')
            self.assertNotEqual(malformed.returncode, 0)
            self.assertIn('Duplicate graph edge', malformed.stderr + malformed.stdout)
            missing = execute(root / 'missing', 'balm', '-p', 'factors.loop_enabled:=true')
            self.assertNotEqual(missing.returncode, 0)
            self.assertFalse((root / 'missing').exists())
            duplicate = execute(root / 'balm', 'balm')
            self.assertNotEqual(duplicate.returncode, 0)
            self.assertEqual((session / 'optimized_poses.txt').read_text(), ''.join(poses))
            # Session g2o 的信息矩阵为平移、旋转顺序，包含顶点和原始测量链。
            g2o_rows = [f'VERTEX_SE3:QUAT {i} {.03*i} 0 0 0 0 0 1\n' for i in range(count)]
            g2o_information = ' '.join(str([100, 200, 300, 400, 500, 600][i]) if i == j else '0'
                                       for i in range(6) for j in range(i, 6))
            g2o_rows.extend(f'EDGE_SE3:QUAT {i} {i+1} .03 0 0 0 0 0 1 {g2o_information}\n'
                            for i in range(count-1))
            (session / 'posegraph.g2o').write_text(''.join(g2o_rows))
            # 默认 HBA 自动发现 Session 测量；即使所有平面被过滤也应保持连通。
            automatic = execute(root / 'automatic', 'hba', '-p', 'voxelmap.min_points:=1000000')
            self.assertEqual(automatic.returncode, 0, automatic.stdout + automatic.stderr)
            self.assertIn('Using Session measurements', automatic.stdout + automatic.stderr)
            self.assertIn('no cross-frame planes', automatic.stdout + automatic.stderr)
            auto_last = list(map(float, (root / 'automatic' / 'optimized_poses.txt').read_text().splitlines()[-1].split()))
            self.assertLess(abs(auto_last[3] - .03*(count-1)), 1e-4)
            self.assertLess(abs(auto_last[7]), 1e-4)
            # g2o 存在时仍允许明确选择纯几何模式，缺少关联则保留可诊断错误。
            disconnected = execute(root / 'disconnected', 'hba', '-p', 'factors.odometry_enabled:=false',
                                   '-p', 'voxelmap.min_points:=1000000')
            self.assertNotEqual(disconnected.returncode, 0)
            self.assertIn('window=[', disconnected.stdout + disconnected.stderr)



if __name__ == '__main__':
    unittest.main()
