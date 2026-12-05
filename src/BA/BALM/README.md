# BALM 2.0

## Efficient and Consistent Bundle Adjustment on Lidar Point Clouds

**Note: If your initial pose error is too large in real-world datasets, the plane detection module may not find enough planes (point association) to BA optimization. Our plane determination criteria may be strict for huge initial pose errors. So before optimization, please to check the planes (which are displayed in our implementation). If you really cannot provide better initial poses and want to get accurate results, you can try the process of "coarse-to-fine", namely from large voxel size and loose plane determination criteria, to small voxel size and strict plane determination criteria, using multiple optimization with different point associations.** 

**BALM 2.0** is a basic and simple system to use bundle adjustment (BA) in lidar mapping. It includes three experiments in the paper. We try to keep the code as concise as possible, to avoid confusing the readers. It is notable that this package does not include the application experiments, which will be open-sourced in other projects. The paper  is available on Arxiv and more experiments details can be found in the [video](https://youtu.be/MDrIAyhQ-9E).

<div align="center">
    <img src="./pic/formulation.png" width = 50% >
</div>

**Related papers:**

[Efficient and Consistent Bundle Adjustment on Lidar Point Clouds](https://arxiv.org/abs/2209.08854)

[BALM: Bundle Adjustment for Lidar Mapping](https://ieeexplore.ieee.org/abstract/document/9366383)

## 1. ROS 2 Humble dependencies

This checkout's active package is **BALM 2.0**, named `balm2`, targeting Ubuntu
22.04 / ROS 2 Humble and C++17. It uses PCL, Eigen and Ceres; GTSAM is not needed.

```bash
sudo apt install ros-humble-rclcpp ros-humble-pcl-conversions \
  ros-humble-tf2-ros ros-humble-rviz2 libpcl-dev libeigen3-dev libceres-dev
```

`BALM-old/` is the upstream historical ROS 1 implementation. Its sources are
preserved and a `COLCON_IGNORE` marker excludes it from ROS 2 package discovery.
The `BALM1_test` executable in the active package is migrated alongside the other
comparison methods; the separate legacy online odometry stack is not migrated.

## 2. Build

Run from the workspace root:

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select balm2
source "$WS_DIR/install/setup.bash"
```

All seven original executables are installed: `consistency`, `benchmark_virtual`,
`benchmark_realworld`, `PA_test`, `BAREG_test`, `BALM1_test` and `EF_test`.
Launch files, RViz2 settings and the bundled `datas/` directory are installed into
the package share directory, so launches do not depend on the working directory.

## 3. Run

For a Removert result, use `ros2 launch session_align ba.launch.py config:=...`.
Set `method: balm2` in the task YAML and point `update` to the saved
Removert `update.yaml`. Use `visualization: live` for iteration previews or
`visualization: after` for the final map comparison. Append `rviz:=false`
for headless computation. See the [task YAML example](../../../docs/quickstart.md#用-removert-更新地图再运行-ba).

To run the bundled BALM2 benchmarks directly, use the commands below.

```bash
# Consistency experiment using the bundled simulator scans
ros2 launch balm2 consistency.launch.py

# Virtual point-cloud BA benchmark
ros2 launch balm2 benchmark_virtual.launch.py tseed:=2

# Real-world point-cloud BA benchmark
BALM_DATA="/path/to/input_containing_datas"
BALM_POSES="/path/to/new/optimized_poses.txt"
ros2 launch balm2 benchmark_realworld.launch.py \
  file_path:="$BALM_DATA" output_poses:="$BALM_POSES" voxel_size:=2.0

# Algorithm comparisons: PA_test, BAREG_test, BALM1_test, or EF_test
ros2 launch balm2 compare.launch.py method:=PA_test tseed:=2
```

Every launch accepts `rviz:=false` for headless use and `keep_alive:=false` to exit
after computation. By default, programs stay alive to serve their retained map
and pose messages to RViz. ROS topics retain their upstream names, including the
original spelling `/poseAray`. The fixed frame is `camera_init`; TF uses
`camera_init` and `aft_mapped` without ROS 1's leading slash.

Original terminal prompts are skipped by default (`interactive:=false`), because
ROS 2 launch does not forward terminal input to its child process. To step
through previews manually, run an executable directly instead:

```bash
ros2 run balm2 benchmark_virtual --ros-args -p interactive:=true -p tseed:=2
```

`benchmark_virtual` and all comparison methods accept `winSize`, `sufSize`,
`ptsSize`, `point_noise`, `surf_range` and `tseed`. `benchmark_virtual` also accepts
`full_flag`. The virtual launch retains the upstream launch defaults: 20 poses,
20 planes and 40 points per plane per pose. The comparison launch defaults to
10 poses, 20 planes and 40 points. `tseed` is the actual random seed and now applies
to every comparison method.

For custom consistency/real-world data, `file_path` is the directory **containing
`datas/`**, not an HBA dataset directory. The default is the installed package
share directory. Preserve the original layouts:

```text
<file_path>/datas/consistency/lidarPose.csv
<file_path>/datas/consistency/1.pcd ... 101.pcd
<file_path>/datas/benchmark_realworld/alidarPose.csv
<file_path>/datas/benchmark_realworld/full0.pcd ...
```

Pose files use the upstream format: four comma-separated rows per 4x4 matrix.
The real-world loader retains the upstream timestamp convention in matrix entry
(3,3). A missing/invalid pose file or unreadable scan reports an error and exits.
The consistency playback speed is controlled by `playback_rate` (default 10 Hz).
Optimization timing uses a monotonic clock independent of ROS simulated time.

Point clouds use reliable, transient-local QoS with a history depth of 200,
retaining the upstream scan-chunk publishing pattern for the bundled datasets.
Memory use grows with the retained cloud sizes; large custom datasets may exceed
that history window. RViz2's supplied configuration uses matching topic QoS.

### Migration validation

Validated locally with ROS 2 Humble, PCL 1.12, Eigen 3.4 and Ceres 2.0:

- All seven executables build and complete through their ROS 2 launch files with
  `rviz:=false keep_alive:=false`.
- Bundled real-world BA completes; the 101-scan consistency experiment completes
  its 100-pose optimization and NEES calculation.
- The virtual benchmark and all four comparison methods complete with `tseed:=2`.
- A subscriber connected after virtual BA receives 16,000 retained map points
  and 20 poses. Dynamic TF publishes `camera_init -> aft_mapped`.
- Missing dataset and invalid-size parameters report errors; normal completion,
  interactive cancellation and SIGINT release publishers and nodes cleanly.
- RViz2 YAML classes match the installed plugins and built-in default panels.

These checks validate migration and execution; they do not establish equivalent
accuracy across all datasets or constitute a new scientific benchmark.

For stable observations from a unified alignment, see the [LiDAR BA implementation guide](../../../docs/4.lidar_mapba.md).

## 4. Applications

1. **Lidar-Inertial odometry with sliding window optimization**:  The github of [Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM).
2. **Multiple-Lidar calibration**: The github of [MLCC](https://github.com/hku-mars/mlcc).
3. **Global BA on large-scale dataset**: The github of  [HBA](https://github.com/hku-mars/HBA).

## 5. Acknowledgement

In the development of this package, we refer to [FAST-LIO2](https://github.com/hku-mars/FAST_LIO), [Hilti](https://www.hilti-challenge.com/), [VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) and [UrbanLoco](https://github.com/weisongwen/UrbanLoco) for source codes or datasets.

[BALM知乎链接](https://zhuanlan.zhihu.com/p/711383612)

<a id="parameters"></a>
## ROS 2 参数说明

真实数据的批处理命令：

```bash
source install/setup.bash
ros2 launch balm2 benchmark_realworld.launch.py \
  file_path:=/absolute/path/to/input_containing_datas \
  output_poses:=/absolute/path/to/new/optimized_poses.txt \
  voxel_size:=2.0 interactive:=false keep_alive:=false rviz:=false
```

`file_path` 是包含 `datas/` 的父目录，输入布局见上方 Run 小节。
`output_poses` 输出恢复到原输入地图坐标系的 KITTI 12 列位姿，供后续地图重建使用。

| 参数 | 默认值 | 适用入口与含义 |
| --- | --- | --- |
| `rviz` | `true` | 所有 launch：打开 RViz |
| `interactive` | `false` | 所有 launch：是否等待终端交互；需要交互时直接 `ros2 run` |
| `keep_alive` | `true` | 所有 launch：计算结束后继续保留发布器；批处理设 `false` |
| `file_path` | 安装包 share 目录 | realworld、consistency：包含相应 `datas/` 的父目录 |
| `voxel_size` | `2.0` | realworld：平面关联初始体素尺寸，米，不是输出地图采样尺寸 |
| `output_poses` | 空 | realworld：可选 KITTI 位姿输出文件 |
| `winSize` | virtual `20`，compare `10` | 合成实验的位姿数量，至少 2 |
| `sufSize` | `20` | 合成实验的平面数量，至少 3，保留源码拼写 |
| `ptsSize` | `40` | 合成实验每平面、每位姿的点数，至少 3 |
| `point_noise` | `0.01` | 合成点噪声尺度 |
| `surf_range` | `2.0` | 合成场景平面中心生成范围，正值 |
| `tseed` | `2` | 合成实验随机种子，便于重复对比 |
| `full_flag` | `0` | virtual 的上游兼容字段；当前实现读取后不参与求解分支 |
| `method` | `PA_test` | compare：`PA_test`、`BAREG_test`、`BALM1_test` 或 `EF_test` |
| `pnoise` | `0.02` | consistency：注入噪声参数 |
| `playback_rate` | `10.0` | consistency：结果播放频率，Hz |

合成与对比入口用于算法实验，不能把真实扫描目录直接当作其输入。
统一稳定观测流程使用 [SessionAlign](../../Lifelong/SessionAlign/README.md#parameters) 的
`method: balm2`；实时迭代预览用 `visualization: live`，最终大地图用 Open3D。


## 直接读取 RPGO Session

无需转换：指定 `session_dir`，自动读取 `Scans/000000.pcd ...` 与 `optimized_poses.txt`。
位姿每行 12 个数（KITTI 3×4，传感器到地图），点云必须是对应的传感器局部扫描。
`times.txt` 可选；也支持包含 `session/` 的运行目录。

```bash
ros2 launch balm2 benchmark_realworld.launch.py \
  session_dir:=/absolute/path/to/session \
  output_dir:=/absolute/path/to/new_balm2_result \
  voxel_size:=2.0 interactive:=false keep_alive:=false rviz:=false
```

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `session_dir` | 空 | RPGO Session 或含 `session/` 的运行目录；指定后优先于旧输入路径 |
| `output_dir` | 空 | Session 模式的结果目录，必须在输入目录外且尚不存在；空时自动生成同级目录 |
| `save_map` | `true` | Session 模式下流式导出全量 XYZI 地图；`false` 只保存优化位姿 |

输出 `optimized_poses.txt`（恢复原地图坐标系）、`initial_poses.txt`、指向原扫描的 `Scans/`，
以及可选 `optimized_map.pcd`，原 Session 不修改。失败或中断的输出保留 `.ba_incomplete`。
`file_path` 也可自动识别 Session；旧 `datas/benchmark_realworld/` 输入方式保留。
此入口联合优化全部帧，长时间大规模数据建议使用 HBA 分层入口。
