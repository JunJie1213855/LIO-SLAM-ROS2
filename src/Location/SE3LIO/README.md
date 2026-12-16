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

The following Docker/ROS 1 instructions are upstream references. In this workspace,
use the native **ROS 2 构建与通用运行** section and **ROS 2 执行参数说明** below.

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

先将 `LIVOX_INSTALL` 设为本机 Livox 驱动的 install 目录。ROS 2 同时构建三种雷达读取器，通过 YAML 中的 `lidar_type: livox / velodyne / ouster` 在运行时选择。切换数据集时修改配置即可，无需按雷达类型重新编译。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${LIVOX_INSTALL:?请先设置 Livox 驱动的 install 目录}/setup.bash"
colcon build --executor sequential --packages-select se3_lio
source "$WS_DIR/install/setup.bash"
```

单独运行前端时，按雷达、IMU 话题与外参选择 `config`。Unitree L1 和 UrbanNav 使用 `lidar_type: velodyne`，Avia 使用 `lidar_type: livox`。Unitree L1 读取点云里的逐点时间，UrbanNav 示例根据 Velodyne 方位角估计逐点时间。 [Unitree L1 配置](ros/ros2/config/unitree_l1.yaml) · [UrbanNav 配置](ros/ros2/config/urbannav.yaml) · [Avia 配置](ros/ros2/config/avia.yaml)

`lidar_type: livox` 订阅 `livox_ros_driver2/msg/CustomMsg`；`velodyne` 和 `ouster` 订阅
`sensor_msgs/msg/PointCloud2`，分别采用对应的逐点时间读取方式。节点启动日志会显示实际的类型和话题。
话题名称相同但消息类型不同也无法连接，表现为只有 IMU 输入、没有里程计/点云，RViz 为空。

LTAOM Multilevel 的 Avia 示例（两个终端均先加载本工作区）：

```bash
ros2 launch se3_lio run.launch.py \
  config:="$WS_DIR/src/Location/SE3LIO/ros/ros2/config/avia.yaml" \
  rviz:=true use_sim_time:=true
# 另一个终端
ros2 bag play /home/ros/dataset/LTAOM/Multilevel --clock --rate 0.5
```

### MCD NTU OS1-128（白天 / 夜间）

使用 [mcd.yaml](ros/ros2/config/mcd.yaml)。已检查的输入为
`ntu_day_10_os1_128` 和 `ntu_night_04_os1_128`：点云话题
`/os_cloud_node/points`，IMU 话题 `/os_cloud_node/imu`。
点云 `t` 字段为从扫描起点计算的 uint32 纳秒时间，直接使用 `lidar_type: ouster`。
MCD 消息头时间戳表示扫描终点。配置设置 `sensors.lidar.scan_period: 0.1`、
`sensors.lidar.stamp_at_end: true`，在 IMU 同步和去畸变前按
`header - 0.1 + t/1e9` 计算点时间；不能只在输出轨迹上减去 0.1 秒。
读取后按逐点时间排序，保证同步器使用保留点的最大时间作为扫描末端。

NTU 外参来自数据目录中的官方 `atv_calib.yaml`：
`T_imu_lidar = inverse(T_body_os_imu) * T_body_os_sensor`，旋转为单位阵，
平移为 `[-0.006253, 0.011775, -0.007645]` 米。
这是 Ouster IMU 与 `os_sensor` 点云之间的变换，不可直接填入机体到雷达的标定矩阵。
本配置不适用于更换 IMU 话题或使用另一套标定的 MCD 序列。

两个终端均先进入工作区并加载 `install/setup.bash`。终端 1：

```bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/mcd.yaml" \
  use_sim_time:=true rviz:=true
```

终端 2（等 ROS 1 转换完成、目录中出现 `metadata.yaml` 后播放）：

```bash
ros2 bag play /home/ros/dataset/MCD/ntu_day_10_os1_128 \
  --clock --rate 0.75 --read-ahead-queue-size 300
```

若新版 rosbags 转换结果在 Humble 中报 `Exception on parsing info file ... bad conversion`，
检查 `metadata.yaml` 的 `topic_metadata.offered_qos_profiles`：Humble 要求 YAML 字符串，
空列表应写为 `offered_qos_profiles: '[]'`，不能是未加引号的 `[]`。
本机这两段转换结果已备份为 `metadata.rosbags.yaml.bak` 并修正该字段，数据库未修改。

夜间序列将播放目录替换成 `/home/ros/dataset/MCD/ntu_night_04_os1_128`，
切换序列前重启 LIO，避免两次采集之间的时钟回退与地图状态混用。
`point_filter_num: 3` 降低 128 线输入量；Ouster 读取器的 `max_range: 150.0`
限制最远有效距离；`downsample.resolution: 0.5` 是固定采样尺度，
自适应采样默认关闭；滑动地图限制局部地图范围。`--rate` 是回放倍率，
`--read-ahead-queue-size` 限制预读消息数，避免大点云默认预读队列占用过多内存。
RViz 显示去畸变扫描、近期扫描累计、轨迹和 TF；前端内部使用局部滑动地图，
这里不是保存整段全局地图的流程。

自适应采样使用 [mcd_adaptive.yaml](ros/ros2/config/mcd_adaptive.yaml) 替换上述 `config`。
该配置启用 PD 控制，初始尺度 0.5 米，范围 0.02–1.0 米，目标点数 1000–4000，
其余传感器和地图设置保持相同。日志每约 5 秒显示采样点数、体素尺度和目标点数。
目标点数是软约束；控制器到达尺度上下限时，点数可能仍达不到目标。

### Avia 联用 RPGO

Avia 联用 RPGO 时，前端配置使用 `world → base_link`，后端发布 `map → world`。
在播放 bag 前，另一个终端启动室内回环；此时前端的 `rviz` 设为 `false`，使用后端的联合视图：

```bash
ros2 launch rpgo rpgo.launch.py \
  adapter_config:="$WS_DIR/src/RPGO/config/adapter/se3_lio_avia.yaml" \
  registration_config:="$WS_DIR/src/RPGO/config/registration/loop_indoor_gicp.yaml" \
  descriptor:=sc enable_loop_closing:=true use_sim_time:=true \
  rviz:=true rviz_config:="$WS_DIR/src/RPGO/ros2/rviz/se3_lio.rviz" \
  save_map_path:="$WS_DIR/maps/se3_avia_rpgo_$(date +%Y%m%d_%H%M%S)/optimized_map.pcd" \
  save_map_on_shutdown:=true
```

该入口直接加载现有 `loop_indoor_gicp.yaml`：CPU GICP、4 线程、0.3 m 配准降采样；
地点检索使用 Scan Context，位姿图采用默认 Kimera PCM3D + LM。`se3_lio_avia.yaml`
与 Avia 外参一致，输入点云已在 body 系，接入时不会重复应用外参。

```bash
LIO_CONFIG="/path/to/se3_lio.yaml"
ros2 launch se3_lio run.launch.py config:="$LIO_CONFIG" use_sim_time:=true rviz:=true
```

单独启动 SE(3)-LIO 时，RViz 的 Fixed Frame 随配置中的 `odom_frame_id` 设置。UrbanNav、Unitree L1 和 Avia 都使用 `world`。通过 RPGO 打开联合视图时，RViz 使用 `map`，由 RPGO 发布 `map → world`。

使用另一个已加载同一工作区的终端回放。

```bash
BAG_DIR="/path/to/rosbag2_directory"
ros2 bag play "$BAG_DIR" --clock
```

联用 RPGO 时，在前端设置 `rviz:=false`，随后单独启动 `rpgo rpgo.launch.py`。Unitree 使用 `se3_lio_unitree.yaml` 适配器，UrbanNav 使用 `se3_lio.yaml`，RViz 均选择 `se3_lio.rviz`。前端输出 `/local/odometry` 和 `/local/cloud_registered_body`，两者以扫描结束时间对齐。回放时前后端均设置 `use_sim_time:=true`，实时采集时均设置为 `false`。 [Unitree 示例](../../../docs/quickstart.md#二unitree-四阶段流程) · [UrbanNav 示例](../../../docs/quickstart.md#三urbannav-在线回环与地图保存)

C++ 节点把当前位姿的 6×6 边缘协方差填入 `/local/odometry` 的 `pose.covariance`。
它从滤波器的机体系右扰动坐标转到里程计固定轴后，按 ROS 的平移、旋转顺序发送。
RPGO 可以用 `graph_odom_covariance_mode:=pose_marginals` 接收并近似计算里程计边权重。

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

The parameter groups below apply to the ROS2 `config/` YAMLs.

| Group | Key | Meaning |
|-------|-----|---------|
| topics | `imu_topic`, `lidar_topic` | input topic names |
| input | `lidar_type` | ROS 2 runtime reader: `livox`, `velodyne` (default), or `ouster` |
| `sensors/imu` | `acc_cov`, `gyr_cov`, `b_acc_cov`, `b_gyr_cov` | IMU noise / bias covariances |
| `sensors/lidar` | `min_range`, `range_cov`, `angle_cov` | LiDAR range gate and measurement noise |
| `sensors/lidar` | `point_filter_num` | keep every Nth raw point (1 = keep all) |
| `sensors` | `t_exts`, `R_exts` | LiDAR→IMU extrinsic: 3 translation values (m) and 9 rotation values in row-major order |
| `downsample` | `resolution` | input downsample voxel size (m) |
| | `max_iter` | max iterations per update |
| `voxel_map` | `resolution`, `max_layer`, `layer_size`, `max_point_size`, `plane_threshold` | voxel map structure and plane fitting |

ROS 2 外参采用平移向量和旋转矩阵，满足 `p_imu = R_exts * p_lidar + t_exts`：

```yaml
sensors:
  t_exts: [-0.5165, 0.02326, -0.0284]
  R_exts: [1.0, 0.0, 0.0,
           0.0, 1.0, 0.0,
           0.0, 0.0, 1.0]
```

`R_exts` 按行展开为 `[r11,r12,r13,r21,r22,r23,r31,r32,r33]`，需要满足
`R^T R = I`、`det(R) = +1`（校验容差 `1e-5`）。节点会拒绝长度错误、非有限值、
非法旋转和旧 `sensors.q_exts` 配置，避免使用错误外参启动。现有 ROS 2 配置已等价转换；
ROS 1/独立 Python 数据集 YAML 仍可用 `q_exts: [w,x,y,z]`，Python 加载器兼容这两种格式。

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


### Adaptive voxelization on narrowwide

The optional `adaptive_voxelization` block controls scan downsampling before
point covariance calculation and scan-to-map matching. The current
[narrowwide.yaml](ros/ros2/config/narrowwide.yaml) uses fixed 0.25 m sampling.
Setting `adaptive_voxelization.enable: true` enables the configured 0.02–0.3 m range.
Replay the narrowwide bag using `/velodyne_points` and `/vectornav/IMU`.

```bash
LIO_CONFIG="$(ros2 pkg prefix --share se3_lio)/config/narrowwide.yaml"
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

Earlier Handheld-A-02 trials on 2026-12-01 used separate fixed, controlled adaptive
and combined settings. Each 145-second replay retained 1436 diagnostic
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

Use ROS 2 topics to inspect the odometry pose with covariance and the sampled scan size during playback.

```bash
ros2 topic echo /local/odometry --field pose
ros2 topic echo /local/cloud_registered_body --field width
```

<a id="parameters"></a>
## ROS 2 执行参数说明

从工作区根目录加载 `source install/setup.bash` 后执行：

```bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/nclt.yaml" \
  use_sim_time:=true rviz:=false
```

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `config` | 包内 `config/examples.yaml` | ROS 2 参数 YAML 的路径，建议传绝对路径 |
| `use_sim_time` | `false` | `true` 使用 bag 或数据发布器的 `/clock` |
| `rviz` | `false` | 启动前端 RViz，固定坐标系由 YAML 的 `odom_frame_id` 决定 |

配置按雷达、时间格式和外参选择：[NCLT](ros/ros2/config/nclt.yaml)、
[Avia](ros/ros2/config/avia.yaml)、[Unitree](ros/ros2/config/unitree_l1.yaml)、
[UrbanNav](ros/ros2/config/urbannav.yaml)。NCLT 原始数据发布命令见 [Quickstart](../../../docs/quickstart.md)。

| YAML 参数 | 含义 |
| --- | --- |
| `lidar_type` | 运行时选择 `livox`、`velodyne`、`ouster`，无需切换编译宏 |
| `lidar_topic` / `imu_topic` | 输入话题；Livox 为 `CustomMsg`，其他为 `PointCloud2` |
| `odom_frame_id` / `body_frame_id` | 连续里程计世界系和机体系；本工作区配置通常为 `world`、`base_link` |
| `sensors.t_exts` | LiDAR 到 IMU 的平移 `[x,y,z]`，米 |
| `sensors.R_exts` | LiDAR 到 IMU 的旋转矩阵，9 个行优先元素，须满足正交且行列式为 +1 |
| `sensors.imu.acc_cov` / `sensors.imu.gyr_cov` | 加速度计、陀螺仪噪声配置 |
| `sensors.lidar.min_range` | 最近有效距离，米 |
| `sensors.lidar.point_filter_num` | 点采样间隔 |
| `sensors.lidar.scan_period` | 扫描周期，秒 |
| `sensors.lidar.stamp_at_end` | 消息时间戳是否表示扫描末端，须匹配输入点时间 |
| `sensors.lidar.max_range` | Ouster 最远有效距离，米；MCD 为 150，默认 1e6 |
| `sensors.lidar.range_cov` / `sensors.lidar.angle_cov` | 点测量的距离、角度噪声参数 |
| `downsample.resolution` | 固定采样体素尺寸，米 |
| `max_iter` | 每帧更新的最大迭代次数 |
| `voxel_map.resolution` / `voxel_map.max_layer` | 局部地图根体素尺寸（米）与细分层数 |
| `voxel_map.map_sliding_en` / `voxel_map.half_map_size` | 滑动局部地图开关及各轴半宽；半宽单位为根体素数，不是米 |
| `adaptive_voxelization.enable` | 开启自适应体素采样 |
| `adaptive_voxelization.min_points` / `adaptive_voxelization.max_points` | 自适应采样的目标点数范围 |
| `adaptive_voxelization.min_leaf_size` / `adaptive_voxelization.max_leaf_size` | 自适应采样尺度的下限、上限，米 |
| `verbose` | 输出详细运行信息 |

ROS 2 配置使用 `t_exts + R_exts`，不接受旧的 `q_exts`。
`/local/odometry` 和 `/local/cloud_registered_body` 采用同一帧扫描结束时间；
连接 RPGO 选择 `cloud_coordinates: body`。显示全局地图见 [可视化指南](../../../docs/6.visualization.md)。
