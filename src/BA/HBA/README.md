# HBA: A Globally Consistent and Efficient Large-Scale LiDAR Mapping Module

## **1. Introduction**
**HBA** is developed to resolve the issue that the divergence within the point cloud map cannot be fully eliminated after pose graph optimization (PGO). Though PGO is time-efficient, it does not directly optimize the mapping consistency. LiDAR bundle adjustment (BA) could mitigate this issue; however, it is too time-consuming on large-scale maps. HBA proposes a hierarchical structure to divide the huge LidAR BA problem into multiple smaller BA problems and use the PGO to smoothly update the entire LiDAR poses. HBA could achieve similar accuracy compared with the original BA method but with much less computation time.

<div align="center">
  <div align="center">
    <img src="figure/lidar_frame.png"  width="100%" />
  </div>
  <font color=#a0a0a0 size=2>Pyramid structure of our proposed Hierarchical Bundle Adjustment.</font>
</div>

## **2. Paper and Video**
Our paper has been publised on [IEEE RA-L](https://ieeexplore.ieee.org/abstract/document/10024300) and the corresponding video could be watched on [Bilibili](https://www.bilibili.com/video/BV1Qg41127j9/?spm_id_from=333.999.0.0) or [YouTuBe](https://youtu.be/CuLnTnXVujw). If you find our work useful in your research, please consider citing:

```
@ARTICLE{10024300,
  author={Liu, Xiyuan and Liu, Zheng and Kong, Fanze and Zhang, Fu},
  journal={IEEE Robotics and Automation Letters}, 
  title={Large-Scale LiDAR Consistent Mapping Using Hierarchical LiDAR Bundle Adjustment}, 
  year={2023},
  volume={8},
  number={3},
  pages={1523-1530},
  doi={10.1109/LRA.2023.3238902}}
```

## **3. Run the Code**
### 3.1 Prerequisites
This package targets **Ubuntu 22.04 / ROS 2 Humble**, C++17, PCL, Eigen3 and GTSAM 4.x.
It uses `ament_cmake` and `rclcpp`.

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select hba
source "$WS_DIR/install/setup.bash"
```

Build against the PCL, Eigen and GTSAM versions selected for the workspace. Set the location of GTSAM consistently in the workspace build defaults.

Use a working copy of the dataset. HBA replaces `pose.json` in the data directory. Adjust the filename padding and the number of layers to match the dataset.

```bash
HBA_DATA="/path/to/hba_input"
ros2 launch hba hba.launch.py data_path:="$HBA_DATA" \
  total_layer_num:=2 thread_num:=4 pcd_name_fill_num:=6
ros2 launch hba visualize.launch.py file_path:="$HBA_DATA" \
  pcd_name_fill_num:=6 rviz:=true
```

Evaluate an existing PCD with the standalone metric node.

```bash
MAP_PCD="/path/to/map.pcd"
ros2 launch hba MME_evaluate.launch.py file_path:="$MAP_PCD" THR_NUM:=8
```

For a SessionAlign update result, use `ros2 launch session_align ba.launch.py config:=...`.
In the task YAML set `update` to the saved result `update.yaml`, set
`method: hba` and `visualization: after`, and choose a fresh `output_dir`.
RViz opens by default. See the [LiDAR BA guide](../../../docs/4.lidar_mapba.md).

### 3.2 File Structure
To test on your own data, please prepare the file structure as follows: a folder named `pcd` containing point clouds and a `pose.json` file containing the initial poses of each LiDAR scan. Despite its name, `pose.json` is whitespace-separated text, one pose per line, in the format `tx ty tz qw qx qy qz`. PCD scans must be expressed in their local LiDAR frames and indexed from zero. Each hierarchy layer needs at least `WIN_SIZE` poses; reduce `total_layer_num` for small datasets.
```
.
├── pcd
│   ├── 0.pcd
│   └── 1.pcd
└── pose.json
```
### 3.3 Important Parameters
#### in `hba.launch.py` file
* `total_layer_num`: number of layers used in HBA. Default value is `3`.
* `pcd_name_fill_num`: number of prefix zeros in pcd file name (e.g., if pcd starts with `00000.pcd`, please fill in `5`). Default value is `0`.
* `thread_num`: number of threads used in cpu parallel computation. Default value is `16`.
* `downsample_size`: local BA sampling in metres. Default `0.1`; `0` disables sampling.
* `global_downsample_size`: global BA sampling in metres. Default `0.1`.
* `merged_downsample_size`: sampling of merged submaps passed to the next layer. Default `0.05`.

For approximately 5,000 scans on a 16 GB machine, start with
`total_layer_num:=4 thread_num:=2 downsample_size:=0.3 global_downsample_size:=0.5 merged_downsample_size:=0.3 rviz:=false`.
The additional layer reduces the global window; coarser sampling reduces geometric
detail as well as memory use. Original input scans are retained for map export.

#### in `hba.hpp` file
* `voxel_size`: initial voxel size used in LiDAR BA. Default value is `4.0`.
* `eigen_ratio`: threshold used to determine whether this voxel contains valid plane feature. Larger value means less strict threshold. Default value is `0.1`.
* `reject_ratio`: threshold used to reject the largest certain amount of voxels (residuals) used in optimization. Default value is `0.05`.
#### in `ba.hpp` file
* `WIN_SIZE`: window size used in local BA. Default value is `10`.
* `GAP`: stride size between the start of each two adjacent windows. Default value is `5`.
* `layer_limit`: the maximum number of voxel recut times in LiDAR BA. Default value is `2`.

Remark: in the `global_ba` function, we use a slightly larger `eigen_ratio=0.2` parameter than that in local BA, which usually leads to a faster convergence. However, you could adjust them in `cut_voxel` function from the `hba.cpp` file. Smaller voxel size and eigen ratio parameters usually lead to a better accuracy but a longer computation time.

### 3.4 Try Our Data
The zipped pcd files and their initial poses of our self-collected [park](https://drive.google.com/file/d/1vjmTiNULlrZ_7FMSDDy7w2Xw0_B1oz8D/view?usp=sharing) and the public [KITTI 07](https://drive.google.com/file/d/16Cck3c6ie_GT5HXHTy5VlxJc5vPC1O4r/view?usp=sharing) dataset have been uploaded to OneDrive. You could download them and directly run the code with the parameters provided.

Remark: `hba.launch.py` only optimizes the LiDAR poses but does not visualize the point cloud map and `visualize.launch.py` is used to view the point cloud map. One more thing, when you launch the `hba.launch.py`, when the launch completes, it only optimizes the poses once. So if you are not satisfied with the result, you could execute the launch again.

### 3.5 ROS 2 Migration Validation

Validated locally on ROS 2 Humble with PCL 1.12 and GTSAM 4.2:

- All three executables build and install, with BA debug publishing both disabled and enabled.
- All Python launch descriptions load; required-input checks exit with an error instead of hanging.
- A synthetic 60-scan dataset completes two-layer HBA and pose graph optimization, preserving 60 output poses.
- MME evaluation runs through its launch file, including `THR_NUM:=1`.
- A subscriber started after visualization receives the retained map, all 60 poses,
  trajectory markers and pose labels.

These are migration smoke checks; optimization accuracy on real datasets has not
been benchmarked. The visualizer builds a complete map in memory, so its memory
use scales with the total number of downsampled points.

## **4. Applications**

### 4.1 Globally Optimize the Point Cloud Mapping Consistency

#### 4.1.1 Close the Loop in Odometry (See Our Results Below on KITTI Sequences)

<div align="center"><img src="figure/kitti.gif"  width="100%" /></div>
<div align="center"><img src="figure/kitti05.jpg"  width="100%" /></div>

#### 4.1.2 Further Optimize the Mapping Consistency (See Our Results on Self-Collected Dataset)
<div align="center"><img src="figure/lg02.jpg"  width="100%" /></div>

### 4.2 Provide a Point Cloud Map with Centimeter-Level of Precision

<!-- #### 3.2.1 HILTI SLAM Challenge
HBA has participated in [HILTI SLAM Challenge](https://hilti-challenge.com/) and achieved centimeter level of precision (millimeter level in some sequences). Currently, HBA ranked #1 on leaderboard of the [HILTI SLAM Challenge 2022](https://hilti-challenge.com/leader-board-2022.html) and #2 on leaderboard of HILTI SLAM Challenge 2023.

<!-- #### 3.2.2 MARSIM -->
[MARSIM](https://github.com/hku-mars/MARSIM) is a lightweight point-realistic simulator for LiDAR-based UAVs, to which **HBA** has contributed more than ten real-world point cloud maps with centimeter-level of precision.

## **5. Acknowledgements**
In the development of **HBA**, we stand on the state-of-the-art work: [BALM2](https://github.com/hku-mars/BALM).

## **6. License**
The source code is released under [GPLv2](LICENSE) license.

We are still working on improving the performance and reliability of our codes. For any technical issues, please contact us via email xliuaa@connect.hku.hk. For commercial use, please contact Dr. Fu Zhang fuzhang@hku.hk.

<a id="parameters"></a>
## ROS 2 执行参数说明

先准备 `pcd/` 和空白分隔的 `pose.json`（`tx ty tz qw qx qy qz`），
使用独立工作目录，程序完成时会更新其中的位姿文件。5006 帧 NCLT 的命令示例：

```bash
source install/setup.bash
HBA_DATA=/absolute/path/to/prepared_hba
ros2 launch hba hba.launch.py data_path:="$HBA_DATA" \
  pcd_name_fill_num:=6 total_layer_num:=4 thread_num:=2 \
  downsample_size:=0.3 global_downsample_size:=0.5 \
  merged_downsample_size:=0.3 rviz:=false
```

| `hba.launch.py` 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `data_path` | 空，运行时必填 | 含 `pcd/` 与 `pose.json` 的工作目录 |
| `pcd_name_fill_num` | `0` | PCD 编号宽度；`6` 对应 `000000.pcd`，`0` 对应 `0.pcd` |
| `total_layer_num` | `3` | 分层数量，至少 2；各层至少有 10 个位姿，长序列增加层数可缩小顶层窗口 |
| `thread_num` | `16` | 分层窗口工作线程与内部求解线程设置；不是总线程数的严格上限 |
| `downsample_size` | `0.1` | 局部 BA 输入采样尺度，米，`0` 关闭采样 |
| `global_downsample_size` | `0.1` | 顶层全局 BA 输入采样尺度，米，`0` 关闭 |
| `merged_downsample_size` | `0.05` | 传给下一层的合并子图采样尺度，米，`0` 关闭 |
| `rviz` | `false` | 是否启动 HBA 调试 RViz；保存的大地图使用 Open3D 查看 |

这些采样值影响优化用的几何约束，不是地图查看器的采样参数。
本机 16 GB 内存的 5006 帧输入使用上述四层配置已完整运行；小数据不要直接照搬四层。
单 RPGO Session 的准备、地图坐标恢复及强度保留见 [BA 指南](../../../docs/4.lidar_mapba.md)。

辅助入口：

```bash
ros2 launch hba visualize.launch.py file_path:="$HBA_DATA" \
  pcd_name_fill_num:=6 downsample_size:=0.1 marker_size:=0.5 rviz:=true
ros2 launch hba MME_evaluate.launch.py file_path:=/absolute/path/to/map.pcd THR_NUM:=8
```

| 辅助参数 | 默认值 | 含义 |
| --- | --- | --- |
| visualize 的 `file_path` | 空，必填 | HBA 数据目录，不是单张地图文件 |
| `downsample_size` / `pcd_name_fill_num` | `0.1` / `0` | 可视化读取采样尺寸（米）与文件编号宽度 |
| `marker_size` / `rviz` | `0.5` / `true` | 位姿标记尺寸及窗口开关 |
| MME 的 `file_path` | 空，必填 | 待评价的单张 PCD 文件 |
| `THR_NUM` | `8` | MME 评价线程数，参数名区分大小写 |

完整地图默认按 [Open3D 全量显示](../../../docs/6.visualization.md) 查看；
原生 visualize 会拼接扫描并发布 ROS 地图。


## 直接读取 RPGO Session

无需转换：指定 `session_dir`，自动读取 `Scans/000000.pcd ...` 与 `optimized_poses.txt`。
位姿每行 12 个数（KITTI 3×4，传感器到地图），点云必须是对应的传感器局部扫描。
`times.txt` 可选；也支持包含 `session/` 的运行目录。

```bash
ros2 launch hba hba.launch.py \
  session_dir:=/absolute/path/to/session \
  output_dir:=/absolute/path/to/new_hba_result \
  total_layer_num:=2 thread_num:=2 rviz:=false
```

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `session_dir` | 空 | RPGO Session 或含 `session/` 的运行目录；指定后优先于旧输入路径 |
| `output_dir` | 空 | Session 模式的结果目录，必须在输入目录外且尚不存在；空时自动生成同级目录 |
| `save_map` | `true` | Session 模式下流式导出全量 XYZI 地图；`false` 只保存优化位姿 |

输出 `optimized_poses.txt`（恢复原地图坐标系）、`initial_poses.txt`、指向原扫描的 `Scans/`，
以及可选 `optimized_map.pcd`，原 Session 不修改。失败或中断的输出保留 `.ba_incomplete`。
`data_path` 也可自动识别 Session；旧 `pcd/` + `pose.json` 输入方式保留。
两层至少需要 55 帧，长时间 NCLT 的四层与低内存参数见 [BA 指南](../../../docs/4.lidar_mapba.md)。
