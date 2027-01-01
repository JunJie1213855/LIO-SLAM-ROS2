# NTU-VIRAL 前端对比实验报告

- 日期：2027-01-01
- 工作区：`/home/ros/ros_ws/LIO-SLAM-ROS2`
- 分支/基线：`main`，`2e21c06` 加本次基准改动
- 硬件：Intel Core i7-10750H（6 物理核 / 12 逻辑核）、15 GiB RAM
- 系统：Ubuntu 22.04.5、Linux 6.8.0、ROS 2 Humble
- 构建：Release（colcon）
- 默认 RMW：Fast DDS

## 1. 目的

在同一台机器、同一份 NTU-VIRAL 数据上比较三个前端：

1. Super-LIO，固定体素滤波，不启用自适应采样；
2. SE(3)-LIO；
3. WEG-LIO，启用自适应采样和 WEG 批选择/弱方向投影。

记录处理速度、进程内存、CPU 等效核数和位置精度。

## 2. 数据与真值

使用 `/home/ros/dataset/NTU-VIRAL` 下的三个序列：

| 序列 | 原始格式 | ROS 2 回放包 | 回放时长 |
| --- | --- | --- | ---: |
| `eee_01` | ROS 2 | `/home/ros/dataset/NTU-VIRAL/eee_01/eee_01` | 398.7 s |
| `sbs_01` | ROS 1 | `/home/ros/dataset/NTU-VIRAL/prepared/sbs_01_ros2` | 354.1 s |
| `nya_01` | ROS 1 | `/home/ros/dataset/NTU-VIRAL/prepared/nya_01_ros2` | 394.9 s |

三套序列都使用 Ouster OS1 的 `/os1_cloud_node1/points` 和 `/imu/imu`。
`sbs_01`、`nya_01` 先解压，再用 `rosbags-convert` 只保留这两个话题转换为
ROS 2 SQLite bag。真值为各序列的 `ground_truth.csv`（Leica 棱镜位置）。

真值只有位置，orientation 为常量单位四元数（`nya_01` 为零四元数），所以
本报告只评估位置 ATE。评估将真值按估计时间戳线性插值，然后用 SE(3)
Umeyama 对齐（尺度固定为 1）后计算误差。对齐会吸收 LIO 世界系与 Leica
坐标系之间的恒定外参，因此“对齐旋转角”不代表 LIO 的旋转误差。

## 3. 前端配置

| 项目 | Super-LIO | SE(3)-LIO | WEG-LIO |
| --- | --- | --- | --- |
| 配置 | [NTU.yaml](../../src/Location/SuperLIO/config/common/NTU.yaml) | [ntu.yaml](../../src/Location/SE3LIO/ros/ros2/config/ntu.yaml)（本次新增） | [NTU_adaptive_weg.yaml](../../src/Location/WEGLIO/config/common/NTU_adaptive_weg.yaml)（本次新增） |
| 话题 | `/os1_cloud_node1/points`、`/imu/imu` | 同左 | 同左 |
| 原始点过滤 | `filter_rate: 3` | `point_filter_num: 1` | `filter_rate: 3` |
| 距离过滤 | `blind 2.0 m`、`maxrange 150 m` | `min_range 0.25 m`、默认最大距离 | `blind 2.0 m`、`maxrange 150 m` |
| 降采样 | 固定 0.5 m | 固定 0.5 m | 自适应，初始 0.5 m，范围 0.02–1.0 m，目标点 1000–4000 |
| 观测/退化策略 | 普通点到面 ESKF；DA-LIO 关闭 | SE(3) 迭代；自适应 voxelization 关闭 | WEG 核心路径开启：`min_eigenvalue 20`、`batch_size 256`、`dense_max_points 8000` |
| 局部地图 | OctVoxMap 0.5 m | VoxelMap 1.0 m，`max_point_size 1000`，滑动窗口 `half_map_size 100` | OctVoxMap 0.5 m |

> **注意输入密度差异。** Super-LIO 和 WEG-LIO 的仓库 NTU 配置每 3 个原始点取 1 个，
> 且设置 2 m 盲区；SE(3)-LIO 使用全部原始点、最小距离 0.25 m。因此下面的
> 速度/CPU/内存差异包含了输入规模差异，不是“同输入、同预处理的算法效率”
> 对比。如果需要严格控制变量，应将 SE(3)-LIO 的 `point_filter_num` 改为 3、
> `min_range` 改为 2.0，或把 Super-LIO/WEG-LIO 的过滤改为 1 后重跑。

WEG 的可选 `lio.weg.weak_gain`（early-stop）没有开启；核心 WEG 批选择与
弱方向投影已全部开启。

## 4. 测量方法

- 每个方法/序列运行一次完整序列，回放倍率 1.0，节点日志级别 `warn`。
- 不启动 RViz、RPGO、逐点观测诊断或 `/lio/observation/points` 订阅。
- `benchmark_lio_nodes.py` 直接读取只读 SQLite bag，按 bag 时间戳发布
  IMU（best effort）和点云（reliable），采样被测节点的 `/proc/<pid>`。
- 最终运行开启可靠点云订阅：Super-LIO/WEG-LIO 使用
  `lio.ros.reliable_lidar:=true`，SE(3)-LIO 使用 `lidar_reliable:=true`。
  这是为了避免 ROS 2 best-effort 点云订阅在连续大消息下丢帧；不加该开关的
  预实验中，Super-LIO 在 `eee_01` 上只处理了 3281/3987 帧。
- Super-LIO/WEG-LIO 的 SuperLIO timer 标签 `StateProcess` 包含
  `undistort`、`downsample_avg`、`Observe`、`map_update`，不包含 `Output`。
  SE(3)-LIO 本次加入了可选 `benchmark_timer:=true`，其 `StateProcess`
  计时覆盖点云外参变换、按时间排序和 `estimatePose()`。
- CPU 百分比以 100% 为一个逻辑核；`CPU 等效核数 = 进程 CPU 时间 / wall
  时间`。进程内存来自 `VmRSS`/`VmHWM`，不包含回放脚本和系统其它进程。
- 机器有 12 个逻辑 CPU，未限制 affinity。Super-LIO/WEG-LIO 使用 TBB 默认
  线程池；SE(3)-LIO 使用 OpenMP 默认 8 线程（`MP_PROC_NUM`）。
- 所有运行处理帧覆盖率在 99.77%–99.95%，没有掉帧造成的轨迹缺口。

## 5. 结果

### 5.1 每条序列

| 方法 | 序列 | 处理帧 | wall (s) | StateProcess mean/p95 (ms) | 平均/峰值等效核 | RSS mean/peak (MiB) | ATE RMSE (m) | ATE max (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Super-LIO | `eee_01` | 3981 | 400.7 | 4.45 / 7.34 | 0.49 / 0.83 | 100.8 / 116.0 | 0.263 | 0.748 |
| Super-LIO | `sbs_01` | 3535 | 356.2 | 3.37 / 5.68 | 0.41 / 0.72 | 85.3 / 92.7 | 0.271 | 0.437 |
| Super-LIO | `nya_01` | 3943 | 396.9 | 2.69 / 4.52 | 0.38 / 0.68 | 74.7 / 79.7 | 0.258 | 0.508 |
| SE(3)-LIO | `eee_01` | 3985 | 400.7 | 65.29 / 89.62 | 4.99 / 7.36 | 753.1 / 1132.0 | 0.211 | 0.396 |
| SE(3)-LIO | `sbs_01` | 3539 | 356.2 | 46.65 / 62.71 | 3.81 / 6.08 | 508.3 / 731.9 | 0.234 | 0.401 |
| SE(3)-LIO | `nya_01` | 3948 | 396.9 | 31.93 / 45.38 | 2.77 / 5.04 | 229.6 / 290.0 | 0.218 | 0.456 |
| WEG-LIO | `eee_01` | 3981 | 400.7 | 3.11 / 4.49 | 0.34 / 0.56 | 104.8 / 122.4 | 0.251 | 0.548 |
| WEG-LIO | `sbs_01` | 3534 | 356.2 | 2.46 / 3.17 | 0.32 / 0.64 | 89.2 / 98.7 | 0.269 | 0.435 |
| WEG-LIO | `nya_01` | 3943 | 396.9 | 2.77 / 4.57 | 0.35 / 0.72 | 79.8 / 84.8 | 0.255 | 0.516 |

所有序列的回放倍率为 1.0，wall 时间约等于回放时长 + 2 s 的收尾等待。
Super-LIO/WEG-LIO 的进程最大线程数为 23，SE(3)-LIO 为 21（包含 ROS/DDS
线程）；实际 CPU 使用量见“平均/峰值等效核”。

### 5.2 方法汇总

| 方法 | 平均 ATE RMSE (m) | 最大 ATE max (m) | 平均/峰值等效核 | 平均/峰值 RSS (MiB) | StateProcess 平均 (ms) | 每帧 CPU 时间 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Super-LIO | 0.264 | 0.748 | 0.42 / 0.83 | 87.0 / 116.0 | 3.50 | 42.8 |
| SE(3)-LIO | 0.221 | 0.456 | 3.86 / 7.36 | 497.0 / 1132.0 | 47.96 | 387.7 |
| WEG-LIO | 0.259 | 0.548 | 0.33 / 0.72 | 91.3 / 122.4 | 2.78 | 33.7 |

“每帧 CPU 时间”是完整进程 CPU 时间除以处理帧数，包含并行线程开销；
它和节点自报的 wall-clock `StateProcess` 不是同一口径。

真值路径长度分别为 237.1 m（`eee_01`）、202.3 m（`sbs_01`）、160.3 m
（`nya_01`）。排除前 2 s 初始化后，各方法平均 ATE RMSE 变化在 0.002 m
以内，完整数值保存在各运行目录的 `evaluation.json`。

用 `evo_ape` 对 Super-LIO 的 `eee_01` 轨迹做交叉检查得到 ATE RMSE 0.264 m，
与本报告评估器的 0.263 m 一致；本报告主结果统一使用线性插值真值的评估器。

## 6. 观察

- **精度**：SE(3)-LIO 在三个序列上都是最低 ATE（平均 0.221 m），相对
  Super-LIO 低约 16%，相对 WEG-LIO 低约 15%。Super-LIO 和 WEG-LIO 的
  ATE 接近，WEG-LIO 平均略低约 2%。
- **速度**：按节点自报 `StateProcess`，WEG-LIO 最快（平均 2.78 ms），
  Super-LIO 为 3.50 ms，SE(3)-LIO 为 47.96 ms。每帧进程 CPU 时间的排序
  一致（33.7 / 42.8 / 387.7 ms）。
- **CPU**：Super-LIO/WEG-LIO 平均只占约 0.3–0.4 个逻辑核，峰值不到 1 核；
  SE(3)-LIO 平均约 3.9 核、峰值 7.4 核。SE(3)-LIO 的 OpenMP 默认 8 线程
  和更密的输入点云（全点 + 0.25 m 最小距离）都需要纳入解释。
- **内存**：Super-LIO/WEG-LIO 峰值约 80–122 MiB；SE(3)-LIO 峰值 290–1132 MiB，
  最大值出现在 `eee_01`。局部地图规模与输入密度差异是主要影响因素。
- **稳定性**：三个方法在所有序列上都保持了 99.8% 以上帧覆盖；SE(3)-LIO
  的输入全部点且处理时间较长，但仍以 1.0 倍速完成全部序列。

## 7. 文件与复现

原始结果（日志、逐帧资源、轨迹、评估 JSON、汇总 CSV/Markdown）位于
`test_results/ntu_viral/`，不入 Git。汇总文件为：

- `test_results/ntu_viral/summary.md`
- `test_results/ntu_viral/summary.csv`
- `test_results/ntu_viral/summary.json`

相关工具：

- [benchmark_lio_nodes.py](../../tools/benchmark_lio_nodes.py)：回放 bag、运行单个 LIO、采样资源；
- [evaluate_ntu_viral.py](../../tools/evaluate_ntu_viral.py)：位置 ATE 评估；
- [summarize_ntu_viral.py](../../tools/summarize_ntu_viral.py)：汇总结果。

每个运行目录的命令和参数可以从 `summary.json` 的 `config`/`executable`/
`sent_imu`/`sent_lidar` 等字段复现；节点原始输出在 `node.log`。

## 8. 本次基准的代码改动

- 新增 SE(3)-LIO NTU ROS 2 配置 `src/Location/SE3LIO/ros/ros2/config/ntu.yaml`。
- 新增 WEG-LIO 自适应+WEG NTU 配置 `src/Location/WEGLIO/config/common/NTU_adaptive_weg.yaml`。
- Super-LIO 和 SE(3)-LIO 增加可选的可靠 LiDAR 订阅参数（默认关闭）。
- SE(3)-LIO 增加可选的 `benchmark_timer`，按 `StateProcess` 输出每帧处理时间。
- 新增上述 benchmark/evaluate/summarize 脚本。
