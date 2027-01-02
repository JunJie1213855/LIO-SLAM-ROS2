# Using the Unitree SuperLIO exports

> **Historical data note**: These Unitree exports were produced with the former SuperLIO
> frontend, which has been removed from the repository. The current LiDAR-IMU frontend is
> WEG-LIO. LAMM script names such as `prepare_superlio.py` and the archive directory name
> `superlio_results` are retained for data compatibility.

This example uses existing Unitree SuperLIO exports. Set workspace, source
export and prepared-dataset paths for your machine:

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export LAMM_ROOT="$WS/src/Lifelong/LAMM"
export EXPORTS=/absolute/path/to/unitree/superlio_results
export LAMM_DATA="$WS/maps/lamm_source_archive/superlio_results"
```

`LAMM_DATA` points outside the source tree. The previously bundled prepared
data and results have been moved here without changing their contents.
For new exports, choose a new output directory under `$WS/maps/`.

| LAMM session | Input export | Scans | Points | Trajectory length |
| --- | --- | ---: | ---: | ---: |
| 0 | firstpart_export | 261 | 234484 | about 100.2 m |
| 1 | secondpart_export | 317 | 267668 | about 138.2 m |

The export script transforms IMU-frame keyframe clouds into each session's map frame using its final optimized path. Therefore, use `is_body=false` and identity extrinsics. `*_dump` is a separate saved graph/submap format; `*_result` is rosbag2 data. The existing `*_export` folders already supply the PCD/pose inputs needed here.

For new exports, prepare a new output directory (skip this step when using
the existing prepared data):

```bash
python3 "$LAMM_ROOT/scripts/prepare_superlio.py" \
  --input "$EXPORTS" --output "$LAMM_DATA"
```

It refuses to overwrite an existing output. It validates manifest timestamps against every pose, preserves XYZ, fills the missing intensity field with zero, renumbers scans from 1, writes original poses in seconds and timestamp-carrier files in `truth/` in nanoseconds. The `truth/` files contain estimated poses, **not independently measured ground truth**. Source files are unchanged.

Prepared structure:

```text
maps/lamm_source_archive/superlio_results/
├── 0/1.pcd ... 261.pcd
├── 1/1.pcd ... 317.pcd
├── 0.txt
├── 1.txt
├── truth/0.txt
├── truth/1.txt
└── preparation.json
```

After building `btc_loop` in the workspace:

```bash
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$LAMM_DATA" \
  data_num:=2 \
  setting_path:="$LAMM_ROOT/btc_test-master/config/config_multi_mapping.yaml" \
  rviz:=true
```

The above configuration accumulates 10 scans for each descriptor cloud; it is an initial setting for these relatively sparse keyframes (median 904 and 830 points per scan). It is not a tuned Unitree configuration; see the observed matching failure below.

After merging finishes, view and save the corrected map:

```bash
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$LAMM_DATA" load_dir:="$LAMM_DATA" \
  data_num:=2 is_rgb:=false is_body:=false rviz:=true
```

Outputs: corrected poses in `pose_correct/0.txt` and `pose_correct/1.txt`, merge diagnostics in `pose_correct/`, and viewer output `result.pcd`. The viewer samples every second point, as in the original implementation.

The recordings overlap in time by approximately 129 seconds and share 52 exact keyframe timestamps. Treat them as overlapping recording segments when interpreting the result, rather than as independent acquisition sessions. Estimated poses copied into `truth/` cannot support absolute accuracy claims. A successful program exit alone does not establish that a cross-session alignment constraint was found; inspect loop/graph diagnostics and the displayed geometry.

## Observed matching failure

The first real run did **not** merge the sessions: both session graphs remained disconnected. Reproduction with the generic settings found a median of five extracted corners per accumulated cloud and no valid coarse-match candidates in all 31 cross-session searches. See [SUPERLIO_DIAGNOSIS.md](SUPERLIO_DIAGNOSIS.md) for measured diagnostics and the corrected disconnected-session prior/scan-index bugs. Re-run after updating the executable; previous `pose_correct/` output from the buggy version is not an aligned result. These launch commands remain valid for processing input, but the current feature/matching configuration is not established to register this dataset successfully.
