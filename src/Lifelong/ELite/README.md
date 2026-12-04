<p align="center">
  <h1 align="center">ELite: Ephemerality meets LiDAR-based Lifelong Mapping</h1>
  <p align="center">
    <a href="https://scholar.google.com/citations?hl=en&user=n15gehEAAAAJ"><strong>Hyeonjae Gil*</strong></a>
    ·
    <a href="https://scholar.google.com/citations?hl=en&user=t_5U_98AAAAJ"><strong>Dongjae Lee*</strong></a>
    ·
    <a href="https://scholar.google.com/citations?hl=en&user=9mKOLX8AAAAJ"><strong>Giseop Kim</strong></a>
    ·
    <a href="https://scholar.google.com/citations?hl=en&user=7yveufgAAAAJ"><strong>Ayoung Kim</strong></a>
  </p>
  <p align="center">(* Equal Contribution)</p>
  <!-- <h3 align="center"><a href="https://arxiv.org/abs/2502.13452">Arxiv</a> | <a href="https://arxiv.org/abs/2502.13452">Paper</a> | <a href="https://www.youtube.com/watch?v=xZwzNgcHqjc">Video</a></h3> -->
  <h3 align="center"><a href="https://arxiv.org/abs/2502.13452">Arxiv</a> | <a href="https://www.youtube.com/watch?v=xZwzNgcHqjc">Video</a></h3>
  <div align="center"></div>
</p>

<p align="center">
  <img src="./assets/ELite_main.png" width="80%" />
</p>

## About ELite

**ELite** is a LiDAR-based lifelong mapping framework that integrates *ephemerality*—the likelihood of a point being transient or persistent—into the entire pipeline. Unlike binary classifications of map elements (static vs. dynamic), ELite introduces a two-stage ephemerality concept to represent changes across different time scales:
- **Local ephemerality**: Captures short-term variations (e.g., moving cars vs. parked cars).
- **Global ephemerality**: Represents long-term changes (e.g., parked cars vs. new buildings)

By leveraging ephemerality, ELite seamlessly aligns multiple sessions, removes dynamic objects, and matains accurate maps.

<p align="center">
  <img src="./assets/ELite_pipeline.png" width="80%" />
</p>

## Installation

### 1. Clone the repository
```bash
git clone git@github.com:dongjae0107/ELite.git
```

### 2. Set up conda environment
We tested with python 3.10, but any python version will work fine.
```bash
conda create -n elite python=3.10
conda activate elite
```

### 3. Install requirements

```bash
cd ELite
pip install -e .
```
**Optional:** For CUDA-accelerated matching, we recommend installing `pygicp` and using the `PyGICPScanMatcher`. Follow the instructions below or refer to the [fast_gicp repository](https://github.com/koide3/fast_gicp) for more details.

```bash
git clone git@github.com:koide3/fast_gicp.git
cd fast_gicp
python3 setup.py install --user
```

## ROS 2 Humble

从工作区根目录构建。ROS 节点使用系统 Python。如果缺少 Python 依赖，可在构建前用
`/usr/bin/python3 -m pip install --user -r src/Lifelong/ELite/requirements.txt` 安装。

```bash
source /opt/ros/humble/setup.bash
colcon build --executor sequential --packages-select elite
source install/setup.bash
```

复制两份 [配置模板](config/sample.yaml)，分别作为首会话和后续会话的配置。

```bash
ELITE_RUN="$PWD/maps/elite_run"
mkdir -p "$ELITE_RUN"
cp -n src/Lifelong/ELite/config/sample.yaml "$ELITE_RUN/first.yaml"
cp -n src/Lifelong/ELite/config/sample.yaml "$ELITE_RUN/next.yaml"
```

填写两份 YAML 的 `settings.scans_dir`、`settings.poses_file` 和
`settings.output_dir`。RPGO Session 可使用 `Scans/` 与
`optimized_poses.txt`。相对路径以各自 YAML 所在目录为基准，输出目录使用尚未存在的路径。

- **首会话**删除 `settings.prev_output_dir`，并将 `settings.output_dir` 设为 `first_result`。
- **后续会话**将 `settings.prev_output_dir` 设为 `first_result`，将自己的输出目录设为
  `next_result`，并在 `alignment.init_transform` 给出从新会话坐标系到上一轮长期地图坐标系的粗对齐变换。输入位姿已经在同一个地图坐标系时可用单位矩阵。

大序列通过 `dynamic_object_removal.session_voxel_size` 控制会话地图分辨率。
模板使用 `0.1` 米，增大后会降低内存占用与地图密度。扫描按批次汇总到固定体素网格，
局部瞬态分数按块传播到地图点。这个参数与用于更新概率的
`anchor_voxel_size` 分别控制输出点密度和代表点密度。

```bash
ros2 launch elite run.launch.py config:="$ELITE_RUN/first.yaml" rviz:=false
ros2 launch elite run.launch.py config:="$ELITE_RUN/next.yaml"
```

默认在计算完成后打开 RViz，显示 `/elite/lifelong_map` 和
`/elite/aligned_path`。对应 PCD 已导出时，也可在 Displays 面板启用
`/elite/cleaned_session_map` 和 `/elite/dynamic_points`。设置 `rviz:=false`
时计算完成即退出。输出目录包含 `lifelong_map.pcd`、
`global_ephemerality.npy`、`rev_final_transform.txt` 和 `logs/output.log`。

## Run
### Example - Parkinglot dataset
Download the dataset from this [link](https://drive.google.com/drive/folders/1RPkM3Ge7roeabB2QyJujHGNYqeeuOcOu?usp=sharing) or use the script below to download example sequences (`01` and `02`):

```bash
bash scripts/download_parkinglot.sh
```
To download additional sequences, simply modify the script as needed.

Then, initialize the ELite with first session:
```bash
python3 run_elite.py ./config/parkinglot_first.yaml
```

For the other sessions, run:
```bash
python3 run_elite.py ./config/parkinglot.yaml
```

### Run with Your Own Dataset
#### Data preparation
You need to provide a `Session` as input. Each session must include:
- A `Scans/` folder containing point cloud files (in `.pcd` format), starting from `000000.pcd`
- A `poses.txt` file containing LiDAR poses in KITTI format

The expected directory structure is:

```
Session/
├── poses.txt
└── Scans/
    ├── 000000.pcd
    ├── 000001.pcd
    ├── ...
    └── 00000N.pcd
```

You can easily generate session data using the [saver tool](https://github.com/gisbi-kim/SC-LIO-SAM#applications) provided with [SC-LIO-SAM](https://github.com/gisbi-kim/SC-LIO-SAM).  
Alternatively, [SC-A-LOAM](https://github.com/gisbi-kim/SC-A-LOAM) and [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) are also supported.

#### Initial transform between sessions
To run the alignment module, you need to provide an initial transformation for the new session. Initial transformation is for coarse aligning the first few scans of new session to the previous session's coordinate frame. The simplest method is to use **ICP in CloudCompare** and use the transformation matrix. 
In near future, we are planning to automate this process by introducing global localization-based version (e.g. **Scan Context**) as written in the paper.


#### Run ELite
Once your dataset is prepared, update the parameters in `config/sample.yaml`.
Use `settings.prev_output_dir` for subsequent sessions. Omit it for the first session.

To run ELite:

```bash
python3 run_elite.py ./config/sample.yaml
```

## Citation
If you use ELite for any academic work, please cite our paper.
```bibtex
@INPROCEEDINGS { hjgil-2025-icra,
    author={Hyeonjae Gil and Dongjae Lee and Giseop Kim and Ayoung Kim},
    title={Ephemerality meets LiDAR-based Lifelong Mapping},
    booktitle={Proceedings of the IEEE International Conference on Robotics and Automation (ICRA)},
    year={2025},
    month={May.},
    address={Atlanta},
}
```

## Contact
If you have any questions, please contact:
- Hyeonjae Gil ([now9728@gmail.com]())
- Dongjae Lee ([dongjae0107@gmail.com]())

## Acknowledgement 
This work was supported by the National Research Foundation of Korea (NRF) grant funded by the Korea government (MSIT)(No. RS-2024-00461409), and in part by the Robotics and AI (RAI) Institute.

<a id="parameters"></a>
## ROS 2 执行参数说明

执行方法见上方“ROS 2 Humble”：先准备首会话 YAML，计算成功后再运行后续会话。
Launch 参数为 `config`（必填的算法 YAML 路径）和 `rviz`（默认 `true`）。
`rviz:=false` 时计算完成退出；`true` 时成功后再打开结果窗口。

| YAML 参数 | 含义 |
| --- | --- |
| `settings.scans_dir` | 等宽编号的局部传感器 PCD 目录 |
| `settings.poses_file` | 与扫描逐帧对应的 KITTI 12 列位姿文件 |
| `settings.calib_path` | 可选标定文件路径，按数据读取方式设置 |
| `settings.output_dir` | 本轮结果目录，使用尚不存在的路径 |
| `settings.prev_output_dir` | 上一轮结果目录；首会话删除此字段，后续会话指向上一轮成功结果 |
| `alignment.init_transform` | 新会话到上一轮长期地图的初始变换，行优先 16 元素 4×4 矩阵 |
| `alignment.src_voxel_size` / `alignment.tgt_voxel_size` | 源、目标配准点云的采样尺寸，米 |
| `alignment.icp_max_correspondence_distance` / `alignment.gicp_max_correspondence_distance` | ICP/GICP 对应距离上限，米 |
| `alignment.matcher` | `Open3DScanMatcher` 或 `PyGICPScanMatcher`，后者需额外安装 pygicp |
| `dynamic_object_removal.session_voxel_size` | 会话地图输出体素尺寸，米，控制地图点密度 |
| `dynamic_object_removal.anchor_voxel_size` | 用于概率更新的代表点体素尺寸，米，与输出地图密度分开 |
| `dynamic_object_removal.stride` / `dynamic_object_removal.num_k` | 扫描采样间隔和局部邻域设置 |
| `dynamic_object_removal.min_ratio` / `dynamic_object_removal.max_ratio` / `dynamic_object_removal.num_samples` | 瞬态评分的采样比例范围和采样次数 |
| `dynamic_object_removal.dynamic_threshold` | 局部瞬态分数的动态判定阈值；高于阈值的点进入动态集合 |
| `dynamic_object_removal.save_cleaned_session_map` / `dynamic_object_removal.save_static_dynamic_map` | 是否导出清理地图及静态/动态分类 PCD |
| `map_update.voxel_size` | 长期地图更新的体素尺度，米 |
| `map_update.global_eph_threshold` | 全局瞬态分数筛选阈值 |
| `map_update.remove_dynamic_points` / `map_update.remove_outlier_points` | 更新时的动态点、离群点去除开关 |

模板值见 [config/sample.yaml](config/sample.yaml)，相对路径以本轮 YAML 所在目录为准。
输入格式和粗对齐变换应先核对；ELite 首会话、后续会话均不是在线订阅 LiDAR/IMU 的入口。
最终大地图使用 [Open3D 全量查看](../../../docs/6.visualization.md)。
