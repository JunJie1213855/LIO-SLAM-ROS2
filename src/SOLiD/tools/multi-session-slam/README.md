# SOLiD multi-session SLAM for ROS 2 Humble

The `solid_multi_session` package aligns recorded SOLiD sessions to the first
(reference) session. Build from the parent workspace root and source install/setup.sh.

```bash
ros2 launch solid_multi_session align.launch.py sessions:="/data/first /data/second" save_dir:=/data/new_alignment rviz:=true
```

Each session provides Scans/ (sensor-local XYZI PCD), SOLiDs/, times.txt and
singlesession_posegraph.g2o. The pipeline retrieves R-SOLiD neighbours, estimates
yaw from A-SOLiD, verifies keyframe submaps with GICP, finds a consensus session
transform, and jointly optimizes the graphs. Consecutive odometry edges keep
Gaussian odometry noise; intra-session and cross-session loops use robust loop
noise. Every non-reference session must overlap the reference directly.

`config` defaults to config/lidar.yaml. Retrieval controls include min_score,
knn, candidate_stride and max_verifications. Verification controls include
submap_keyframes, scan_voxel, icp_voxel, icp_max_dist and icp_max_fitness (m²).
Consensus uses trans, rot_deg and min_inliers. Graph sigmas are in metres/degrees.

Outputs: per-session aligned KITTI/TUM poses and inter_session_loops.csv. Topics:
/solid_ms/paths, /solid_ms/loops, /solid_ms/map (frame map). The map is published,
not automatically saved as a merged PCD. No dynamic-object/change removal is
performed. ALIGNED is an algorithm acceptance result; inspect geometry too.
