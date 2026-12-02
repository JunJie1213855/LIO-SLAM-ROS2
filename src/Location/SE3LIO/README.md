<div align="center">
    <h1>SE(3)-LIO</h1>
    <img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" />
    <img src="https://img.shields.io/badge/-Python-blue?logo=python&logoColor=white" />
    <img src="https://img.shields.io/badge/ROS1-Noetic-blue" />
    <img src="https://img.shields.io/badge/ROS2-Humble-blue" />
    <img src="https://img.shields.io/badge/Ubuntu-E95420?logo=ubuntu&logoColor=white" />
    <img src="https://img.shields.io/badge/License-GPL--2.0-green" />
    <a href="https://pypi.org/project/se3-lio/"><img src="https://img.shields.io/pypi/v/se3-lio?logo=pypi&logoColor=white&label=PyPI" /></a>
    <br />
    <a href="https://arxiv.org/abs/2603.16118"><img src="https://img.shields.io/badge/arXiv-b33737?logo=arXiv" /></a>
    <a href="https://youtu.be/PSinH_y6MH4"><img src="https://img.shields.io/badge/YouTube-FF0000?logo=youtube&logoColor=white" /></a>
    <a href="https://se3-lio.github.io/"><img src="https://img.shields.io/badge/Project_Page-2ea44f" /></a>
    <br />
    <br />
    <p align="center">
        <a href="https://youtu.be/PSinH_y6MH4"><img src="pictures/se3-lio-demo.gif" alt="SE(3)-LIO demo (click for full video)" width="640" /></a>
        <br />
        <sub><a href="https://youtu.be/PSinH_y6MH4">▶ Click the demo for the full video</a></sub>
    </p>
    <p><strong><em>Smooth IMU propagation with jointly distributed poses on the SE(3) manifold for accurate and robust LiDAR-Inertial Odometry.</em></strong></p>
</div>

______________________________________________________________________

## :open_file_folder: Layout

SE(3)-LIO ships as ROS1 and ROS2 nodes built on a shared ROS-agnostic C++ core:

- `cpp/se3_lio/` — ROS-agnostic C++ core (state estimation, map management, pipeline)
- `ros/ros1/` — ROS1 (Noetic, catkin) node, launch, config, rviz
- `ros/ros2/` — ROS2 (Humble, ament/colcon) node, launch, config, rviz
- `config/` — dataset configs (extrinsic + topics) for the Python CLI / benchmark
- `docker/ros1/`, `docker/ros2/` — Docker setup for building and running each

______________________________________________________________________

## :package: Build & Run

All build and run steps run **inside Docker** — on the host you only build the
image and drop into the container.

<details>
<summary><b>ROS 1 (Noetic)</b></summary>

### Build

```bash
# host
bash docker/ros1/build_docker.sh     # builds se3_lio:ros1
bash docker/ros1/run_docker.sh       # drops into /ws inside the container

# inside the container
cd /ws
catkin build se3_lio                 # default ouster; -DLIDAR_TYPE=livox|hesai to switch
source devel/setup.bash
```

The LiDAR input type is a **build option** — pass
`--cmake-args -DLIDAR_TYPE=ouster|hesai|livox` (default `ouster`). No source edits
needed; `ouster`/`hesai` use `PointCloud2`, `livox` uses Livox `CustomMsg`.

### Run

```bash
roslaunch se3_lio run_se3lio_ntu.launch use_sim_time:=true   # NTU VIRAL
roslaunch se3_lio run_se3lio_ncd.launch use_sim_time:=true   # Newer College (Multi-Cam)
BAG_FILE="/path/to/data.bag"
rosbag play --clock "$BAG_FILE"
```

`use_sim_time:=true` makes the node follow the bag clock (`rosbag play --clock`
publishes `/clock`). For live sensors, omit it — the default is `false`.
Configs live in [ros/ros1/config/ntu.yaml](ros/ros1/config/ntu.yaml)
and [ros/ros1/config/ncd.yaml](ros/ros1/config/ncd.yaml);
swap datasets by editing the `<rosparam … file=…/>` line in the launch file.
The launch opens RViz automatically — it needs a display: launch via
`run_docker.sh` and run `xhost +local:root` on the host.

</details>

## ROS 2 构建与通用运行

先将 `LIVOX_INSTALL` 设为本机 Livox 驱动的 install 目录。工作区默认构建 Velodyne 版本。切换 `LIDAR_TYPE` 时可用 `velodyne`、`ouster` 或 `livox`，并保留 `colcon_defaults.yaml` 中的共享构建参数。已有其他雷达类型的构建缓存时重新配置。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${LIVOX_INSTALL:?请先设置 Livox 驱动的 install 目录}/setup.bash"
colcon build --executor sequential --packages-select se3_lio
source "$WS_DIR/install/setup.bash"
```

节点终端按雷达、IMU 话题与外参选择配置。

```bash
LIO_CONFIG="/path/to/se3_lio.yaml"
ros2 launch se3_lio run.launch.py config:="$LIO_CONFIG" use_sim_time:=true rviz:=true
```

使用另一个已加载同一工作区的终端回放。

```bash
BAG_DIR="/path/to/rosbag2_directory"
ros2 bag play "$BAG_DIR" --clock
```

实时传感器运行时设 `use_sim_time:=false`。原生入口读取 `config`，RPGO 组合入口读取 `sensor_config` 和 `adapter_config`。前端实现见 [前端与回环流程](../../../docs/1.lio_loop_rpgo.md)。Velodyne 配置示例见 [UrbanNav 和 narrowwide 参数](ros/ros2/config)。

<details>
<summary><b>Python bindings (pybind11)</b></summary>

The core is exposed to Python via pybind11 ([python/](python)). Linux x86_64
wheels are on PyPI, so most users can just:

```bash
pip install se3-lio          # add [viz] for the live Polyscope viewer
```

### Build from source

The C++ core needs OpenMP (libgomp); Eigen and Sophus are fetched and compiled
in. Build **inside the ROS2 Docker image**, where OpenMP is available.

```bash
# inside the se3_lio:ros2 container
pip install pybind11 scikit-build-core pydantic
pip install --no-build-isolation ./python/      # self-contained wheel ($ORIGIN RPATH)
pytest python/tests/
```

### Use

```python
from se3_lio import SE3LIO, SE3LIOConfig, load_node_params

p = load_node_params("config/ntu.yaml")   # same mapping as the node
odom = SE3LIO(p["config"], p["extrinsic"])

# points (N,3) · point_times (N,) offsets [s] · imu (M,7) [t,ax,ay,az,gx,gy,gz]
state = odom.register_frame(points, point_times, imu, frame_stamp)
print(state.pose, state.vel, state.covariance)
```

`register_frame` reproduces the node's per-frame data path (build measurement →
apply extrinsic → sort by timestamp → `estimatePose`).

### CLI pipeline

`se3_lio_pipeline` runs odometry over a rosbag and writes a TUM trajectory — the
offline Python equivalent of the node. Input is auto-detected: a rosbag2
directory → ROS2/Livox, a `*.bag` file → ROS1/Ouster.

```bash
# ROS2 / Livox
BAG_DIR="/path/to/rosbag2_directory"
LIO_CONFIG="/path/to/my_rig.yaml"
se3_lio_pipeline "$BAG_DIR" --config "$LIO_CONFIG" --imu-topic /livox/imu --lidar-topic /livox/lidar --max-frames 300
# ROS1 / Ouster (e.g. NTU VIRAL)
se3_lio_pipeline eee_01.bag --config config/ntu.yaml --max-frames 1500
# ROS1 / Ouster (e.g. Newer College Multi-Cam)
se3_lio_pipeline MathsHard_MC.bag --config config/ncd.yaml --max-frames 1500
```

Add `--visualize` for a live [Polyscope](https://polyscope.run) viewer (current
scan + trajectory, play/pause/step) — needs `pip install se3-lio[viz]`.

See [python/README.md](python/README.md) for the full API and supported inputs.

</details>

______________________________________________________________________

## :gear: Configuration

The same parameter groups apply to both ROS1 and ROS2 (in their respective
`config/` yaml):

| Group | Key | Meaning |
|-------|-----|---------|
| topics | `imu_topic`, `lidar_topic` | input topic names |
| `sensors/imu` | `acc_cov`, `gyr_cov`, `b_acc_cov`, `b_gyr_cov` | IMU noise / bias covariances |
| `sensors/lidar` | `min_range`, `range_cov`, `angle_cov` | LiDAR range gate and measurement noise |
| `sensors/lidar` | `point_filter_num` | keep every Nth raw point (1 = keep all) |
| `sensors` | `t_exts`, `q_exts` | LiDAR→IMU extrinsic (translation, quaternion `w,x,y,z`) |
| `downsample` | `resolution` | input downsample voxel size (m) |
| | `max_iter` | max iterations per update |
| `voxel_map` | `resolution`, `max_layer`, `layer_size`, `max_point_size`, `plane_threshold` | voxel map structure and plane fitting |

______________________________________________________________________

## :construction: Roadmap

- [x] ROS2 (Humble) support
- [x] Python bindings (pybind11) + `se3_lio_pipeline` CLI (ROS2/Livox, ROS1/Ouster); published on PyPI (Linux wheels)
- [ ] More dataset configs and example launches
- [ ] Continuous integration (build checks)

______________________________________________________________________

## :scroll: Citation

If you use SE(3)-LIO in your academic work, please cite our
[paper](https://arxiv.org/abs/2603.16118):

```bibtex
@inproceedings{shin2026icra,
  author    = {Shin, Gunhee and Lee, Seungjae and Kong, Jei and Seo, Youngwoo and Myung, Hyun},
  title     = {SE(3)-LIO: Smooth IMU Propagation With Jointly Distributed Poses on SE(3) Manifold for Accurate and Robust LiDAR-Inertial Odometry},
  booktitle = {Proc. of the IEEE Int. Conf. on Robotics and Automation (ICRA)},
  year      = {2026},
}
```

______________________________________________________________________

## :pray: Acknowledgements

- The voxel map ([cpp/se3_lio/core/temporary/voxel_map_util.{h,cpp}](cpp/se3_lio/core/temporary/voxel_map_util.h))
  is adapted from [HKU-MARS VoxelMap](https://github.com/hku-mars/VoxelMap) (GPL-2.0).
- Thanks to [KISS-ICP](https://github.com/PRBonn/kiss-icp) and
  [GenZ-ICP](https://github.com/cocel-postech/genz-icp), which we referenced for
  the project layout and code structure.

______________________________________________________________________

## License

This project is released under **GPL-2.0**, inherited from the bundled
[HKU-MARS VoxelMap](https://github.com/hku-mars/VoxelMap) component. See [LICENSE](LICENSE).


### Filter diagnostics on narrowwide

The optional `adaptive_voxelization` block controls scan downsampling before
point covariance calculation and scan-to-map matching. The default is disabled;
`ros/ros2/config/narrowwide.yaml` retains fixed 0.3 m sampling. Use the complete
`ros/ros2/config/narrowwide_adaptive_controlled.yaml` for the sampling-only
ablation (same initial 0.3 m resolution, map capacity 200 and other estimator
settings as the fixed baseline). The separately tuned `narrowwide_adaptive.yaml`
uses an initial 0.25 m resolution and map capacity 500, so it is a combined change:

```bash
LIO_CONFIG="$(ros2 pkg prefix --share se3_lio)/config/narrowwide_adaptive_controlled.yaml"
ros2 launch se3_lio run.launch.py \
  config:="$LIO_CONFIG" \
  use_sim_time:=true rviz:=true
```

The controller follows GenZ-LIO's smoothed scene-scale / point-count feedback:
the median range sets a target of 1000–4000 sampled points, and a bounded PD
controller adjusts the voxel leaf size (0.02–0.3 m in the narrowwide config;
the generic default upper bound is 1.0 m). The target is approximate;
it cannot create returns or guarantee usable plane matches. This port retains
SE(3)-LIO's nearest-to-cell-center representative and the same sampled cloud for
estimation and map insertion. It does not add GenZ's hybrid residuals, centroid
sampling, or finer map-insertion cloud. The ESKF noise settings are unchanged.

With diagnostics enabled, a second CSV is derived from the filter CSV name:
`/tmp/se3_adaptive_controlled_filter_sampling.csv` for this config. It records sensor stamp,
raw/probe/sampled counts, the actual leaf size, median/smoothed range, target,
count error and update status. Set `diagnostics.sampling_csv_path` to override
the derived path. Plot both streams after replay:

```bash
python3 tools/lio_debug_examples/plot_sampling_diagnostics.py \
  /tmp/se3_adaptive_controlled_filter_sampling.csv --filter /tmp/se3_adaptive_controlled_filter.csv \
  --out /tmp/nw_se3_adaptive_sampling.png
python3 tools/lio_debug_examples/plot_diagnostics.py \
  /tmp/se3_adaptive_controlled_filter.csv --out /tmp/nw_se3_adaptive_filter.png
```

For a self-contained 145-second test without RViz or a separate bag player,
source ROS/workspace as above and run from the workspace root:

```bash
python3 tools/lio_debug_examples/replay_filter_check.py se3 --duration 145 \
  --config src/se3-lio/ros/ros2/config/narrowwide_adaptive_controlled.yaml \
  --out /tmp/se3_adaptive_check
```

Each output directory must be new. The replay helper records odometry, filter
and sampling CSVs, and generates the diagnostic plots. Increasing observation
counts does not by itself establish observability: parallel planes can still
leave translation/rotation directions weakly constrained.

Local 145-second Handheld-A-02 replay (2026-12-01) retained 1436 diagnostic
rows in each run. In 128–137 s, valid observation counts had median 22 for
fixed sampling, 667.5 for the controlled adaptive config, and 944.5 for the
combined 0.25 m / 500-point-map config. At approximately 136 s, initial-pose
aligned differences from GenZ were respectively 7.39, 1.49 and 0.82 m, with
SO(3) differences 16.88, 8.80 and 7.97 degrees. These are inter-algorithm
differences, not ground-truth errors or a full-sequence accuracy evaluation.
The fixed run reproduced the prior diagnostic log exactly over all 1355
overlapping rows. The first trial with a 1.0 m maximum adaptive leaf size
increased late observation counts but caused severe earlier drift; do not
infer tracking quality from the point-count target alone.

The ROS 2 narrowwide configuration enables `diagnostics.enabled` and writes
`diagnostics.csv_path: /tmp/se3_filter.csv`. Rebuild the `se3_narrowwide` install
and source its setup before replay. Each update flushes its CSV row, and startup
prints the resolved filename. A new node starts a new file at that path.

The recorder captures the first valid LiDAR observation model, computes prior
NIS with the six-dimensional right-local pose covariance, and re-evaluates the
frozen planes at the corrected pose. Translation corrections are world-frame
position differences, rotation corrections are relative rotation vectors, and
local translation covariance is rotated into world axes before exporting its
standard deviation. The ordinary ROS 2 path is LiDAR-only; the optional GPS
update path monitors LiDAR residuals at its combined corrected state.

Use the shared plotting script in the parent workspace:

```bash
DIAGNOSTIC_PLOT="/path/to/plot_diagnostics.py"
FILTER_CSV="/path/to/filter.csv"
PLOT_FILE="/path/to/filter.png"
python3 "$DIAGNOSTIC_PLOT" "$FILTER_CSV" --out "$PLOT_FILE"
```

These metrics require a fresh estimator replay; they cannot be recovered from
an existing odometry-only recording.
