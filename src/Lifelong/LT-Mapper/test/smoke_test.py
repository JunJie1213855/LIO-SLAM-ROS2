#!/usr/bin/env python3
"""Synthetic integration check; this does not measure real-world map quality.

Source ROS 2 Humble and the built package setup files before running.
Outputs and logs are kept in a temporary directory (or --output-dir).
"""
from pathlib import Path
import argparse, math, random, tempfile, yaml
parser = argparse.ArgumentParser(description="Smoke-test installed ROS 2 LT-mapper nodes using synthetic data.")
parser.add_argument('--output-dir', type=Path, default=None)
args = parser.parse_args()
root = args.output_dir or Path(tempfile.mkdtemp(prefix='ltmapper_humble_smoke_'))
root = root.resolve()
root.mkdir(parents=True, exist_ok=True)
rng=random.Random(42)
# An asymmetric static scene, with moving points and a session-specific change.
base=[]
for i in range(1300):
 a=rng.uniform(0,2*math.pi); rad=10+2*math.sin(3*a)+rng.uniform(-.1,.1)
 base.append((rad*math.cos(a),rad*math.sin(a),rng.uniform(-2,2),1.))
for name in ['01','02']:
 d=root/'sessions'/name;(d/'Scans').mkdir(parents=True,exist_ok=True);(d/'SCDs').mkdir(exist_ok=True)
 graph=[]
 for i in range(12):
  pts=list(base)
  for j in range(150):
   pts.append((4+i*.4+rng.random()*.5,3+rng.random()*.5,rng.random(),2.))
  if name=='02':
   pts.extend((6+rng.random(),-4+rng.random(),rng.random(),3.) for j in range(100))
  with (d/'Scans'/f'{i:06}.pcd').open('w') as f:
   f.write(f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA ascii\n')
   f.writelines(' '.join(map(str,p))+'\n' for p in pts)
  (d/'SCDs'/f'{i:06}.scd').write_text('\n'.join(' '.join(str(1+((row*13+col*7)%31)/10) for col in range(60)) for row in range(20))+'\n')
  graph.append(f'VERTEX_SE3:QUAT {i} 0 0 0 0 0 0 1')
  if i:
   upper=' '.join('1' if row==col else '0' for row in range(6) for col in range(row,6))
   graph.append(f'EDGE_SE3:QUAT {i-1} {i} 0 0 0 0 0 0 1 {upper}')
 (d/'singlesession_posegraph.g2o').write_text('\n'.join(graph)+'\n')
 (root/f'{name}_poses.txt').write_text(('1 0 0 0 0 1 0 0 0 0 1 0\n')*12)
params={'sessions_dir':str(root/'sessions'),'central_sess_name':'01','query_sess_name':'02','save_directory':str(root/'aligned'),'numberOfCores':2,'kNumSCLoopsUpperBound':3,'kNumRSLoopsUpperBound':0,'loopFitnessScoreThreshold':0.7}
(root/'slam.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
params=yaml.safe_load((Path(__file__).resolve().parents[1] / 'ltremovert/config/params_ltmapper.yaml').read_text())['/**']['ros__parameters']
params.update(save_pcd_directory=str(root/'updated'),central_sess_scan_dir=str(root/'sessions/01/Scans'),query_sess_scan_dir=str(root/'sessions/02/Scans'),central_sess_pose_path=str(root/'01_poses.txt'),query_sess_pose_path=str(root/'02_poses.txt'),start_idx=0,end_idx=3,num_omp_cores=2)
(root/'removert.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
print(root)

import subprocess, pathlib, time, signal, sys
for pkg,exe,conf in [('ltslam','ltslam_ltslam','slam.yaml'),('removert','removert_removert','removert.yaml')]:
 log=root/f'{pkg}.log'
 with log.open('w') as out:
  p=subprocess.Popen(['ros2','launch',pkg,'run.launch.py' if pkg == 'ltslam' else 'run_ltmapper.launch.py',f'params_file:={root/conf}'],stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
  deadline=time.monotonic()+90
  success=False
  while time.monotonic()<deadline:
   if 'Processing complete' in log.read_text():success=True;break
   if p.poll() is not None:break
   time.sleep(.3)
  if p.poll() is None:
   import os
   os.killpg(p.pid,signal.SIGINT)
  try: p.wait(timeout=5)
  except subprocess.TimeoutExpired:p.kill();p.wait()
 if not success:
  print(log.read_text()[-7000:]);sys.exit(f'{pkg} smoke failed, status {p.returncode}')
 print(f'{pkg}: processing complete, graceful shutdown status={p.returncode}')
assert len(list((root/'aligned').glob('*aft_intersession_loops.txt')))==4
assert (root/'updated/updated_map.pcd').stat().st_size>200
assert (root/'updated/updated_map_strong.pcd').stat().st_size>200
print('PASS: optimized trajectories and updated maps exist')
