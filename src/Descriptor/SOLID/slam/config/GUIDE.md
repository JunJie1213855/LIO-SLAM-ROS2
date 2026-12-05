# Configuration guide

One YAML profile per sensor, read at runtime by the generic ROS 2 node.

| File | Sensor |
| --- | --- |
| `kitti.yaml` | Velodyne HDL-64E (KITTI) |
| `ouster64.yaml` | Ouster OS1-64 |
| `vlp16.yaml` | Velodyne VLP-16 |
| `livox_mid360.yaml` | Livox Mid-360 (vertical FOV -7 ~ +52 deg) |
| `radar_4d.yaml` | 4D imaging radar (sparse: submaps of 20 scans) |
| `unitree_l1.yaml` | Unitree L1 with online loop closure |
| `unitree_l1_no_loop.yaml` | Unitree L1 session recording with online loop closure disabled |
| `urbannav.yaml` | UrbanNav with the SuperLIO VLP-32 input profile |
| [`tools/multi-session-slam/config/`](../../tools/multi-session-slam/config) | multi-session alignment (`lidar.yaml`, `radar_4d.yaml`) |

Copy the closest one for a new sensor and pass its path as `config`.

## Keys

| Section | Key | |
| --- | --- | --- |
| `solid` | `fov_up`, `fov_down` | the sensor's vertical field of view (deg). Set these first |
| | `num_height` | elevation bins, about the number of rings |
| | `num_range`, `num_angle` | range bins (R-SOLiD) and azimuth bins (A-SOLiD, yaw resolution 360 / `num_angle`) |
| | `min_range`, `max_range` | m, points outside are dropped; `max_range` also sets the range bin size |
| | `voxel_size` | m, downsampling before binning; `<= 0` disables it (needed with `use_weight`) |
| | `use_weight` | `true`: each point counts with its `input.weight_field` value (radar power) instead of 1 |
| | `knn` | KD-tree neighbours re-scored per query |
| `keyframe` | `dist`, `angle_deg` | a new keyframe after this much translation (m) or rotation (deg) |
| `submap` | `scans` | scans merged (with the odometry poses) into each keyframe's descriptor; 1 = single scan |
| | `max_dist` | m, only merge scans within this travel distance (0 = no limit) |
| `loop` | `exclude_recent` | the latest N keyframes are never matched (they are trivially similar) |
| | `min_score` | minimum R-SOLiD cosine similarity of a candidate |
| | `max_candidates` | candidates reported per keyframe |
| `input` | `cloud_in_world` | `true` if the cloud is in the odometry frame; it is moved back to the sensor frame |
| | `weight_field` | point field used as the weight (`power`, `intensity`, `rcs`, ...), `""` = none |
| | `extrinsic` | `{t: [x, y, z], R: [9 values, row-major]}`: the sensor in the odometry body frame (e.g. LiDAR in IMU for FAST-LIO) |
| `loop_closing` | `enable` | verify candidates with GICP and optimize the pose graph online (iSAM2) |
| | `submap_keyframes`, `scan_voxel`, `icp_voxel` | ± keyframes per GICP submap, voxel of the stored scans and of the GICP input (m) |
| | `icp_max_dist`, `icp_max_fitness` | GICP correspondence distance (m) and the mean squared residual (m²) to accept a loop |
| | `odom_sigma_*`, `loop_sigma_*` | noise of the odometry and loop edges (loops use a Cauchy kernel) |

## Tuning and sparse scans

Tune `loop.min_score` against geometric checks on your own data. A high descriptor
score alone is not a confirmed loop. `loops.csv` stores retrieval candidates;
only geometrically accepted loops are added to the optional online graph.

For sparse or non-repetitive scans, `submap.scans > 1` accumulates recent clouds
in the current keyframe's sensor frame using odometry. The resulting local
submap is saved in `Scans/`. `submap.max_dist` limits its spatial extent.

## Pitfalls

- **Wrong frame.** SOLiD bins by elevation, so the cloud must be in a frame whose z axis points up. A camera or optical IMU frame (z forward) collapses the descriptor.
- **Wrong FOV.** The extractor clamps elevation indices at the FOV bounds. Configure the real vertical FOV to avoid accumulating out-of-FOV points in boundary bins.
- **Weights with voxels.** `use_weight: true` requires `voxel_size <= 0`.
