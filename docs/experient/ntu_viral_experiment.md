# NTU-VIRAL 前端对比实验报告

> **历史基线说明**：本报告中的 Super-LIO 是已从仓库移除的旧前端；当前主线前端为 WEG-LIO。报告保留 Super-LIO 的原始测量结果和配置引用，用于与 SE(3)-LIO、WEG-LIO 对比，不代表当前仍可单独构建 `super_lio_slam`。

- 日期：2027-01-01；更新：2027-01-02（WEG-LIO 对比 WEG 关闭 / 20-256 / 100-512；当前主结果关闭 WEG）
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
3. WEG-LIO，当前仅启用自适应采样，WEG 批选择/弱方向投影关闭（`lio.weg.enable: false`）；报告同时对比历史上 WEG 开启的 20/256 和 100/512 配置。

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
| 配置 | [NTU.yaml](../../src/Location/SuperLIO/config/common/NTU.yaml) | [ntu.yaml](../../src/Location/SE3LIO/ros/ros2/config/ntu.yaml)（本次新增） | [NTU_adaptive.yaml](../../src/Location/WEGLIO/config/common/NTU_adaptive.yaml)（当前，WEG 关闭）；WEG-on 对比使用 [NTU_adaptive_weg.yaml](../../src/Location/WEGLIO/config/common/NTU_adaptive_weg.yaml) |
| 话题 | `/os1_cloud_node1/points`、`/imu/imu` | 同左 | 同左 |
| 原始点过滤 | `filter_rate: 3` | `point_filter_num: 1` | `filter_rate: 3` |
| 距离过滤 | `blind 2.0 m`、`maxrange 150 m` | `min_range 0.25 m`、默认最大距离 | `blind 2.0 m`、`maxrange 150 m` |
| 降采样 | 固定 0.5 m | 固定 0.5 m | 自适应，初始 0.5 m，范围 0.02–1.0 m，目标点 1000–4000 |
| 观测/退化策略 | 普通点到面 ESKF；DA-LIO 关闭 | SE(3) 迭代；自适应 voxelization 关闭 | 仅自适应采样；WEG 批选择/弱方向投影关闭（`lio.weg.enable: false`） |
| 局部地图 | OctVoxMap 0.5 m | VoxelMap 1.0 m，`max_point_size 1000`，滑动窗口 `half_map_size 100` | OctVoxMap 0.5 m |

> **注意输入密度差异。** Super-LIO 和 WEG-LIO 的仓库 NTU 配置每 3 个原始点取 1 个，
> 且设置 2 m 盲区；SE(3)-LIO 使用全部原始点、最小距离 0.25 m。因此下面的
> 速度/CPU/内存差异包含了输入规模差异，不是“同输入、同预处理的算法效率”
> 对比。如果需要严格控制变量，应将 SE(3)-LIO 的 `point_filter_num` 改为 3、
> `min_range` 改为 2.0，或把 Super-LIO/WEG-LIO 的过滤改为 1 后重跑。

当前 WEG 关闭，WEG 相关开关（包括 `lio.weg.weak_gain`）都不生效。历史
WEG-on 对比结果中，核心 WEG 批选择与弱方向投影开启，`weak_gain` 仍未开启；
三组配置的对比见 5.3 节。

## 4. 测量方法

- 每个参数配置/方法/序列运行一次完整序列，回放倍率 1.0，节点日志级别 `warn`。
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
- 当前主结果处理帧覆盖率在 99.80%–99.95%，没有掉帧造成的轨迹缺口。
- 当前 WEG-off（adaptive-only）运行的 timer 中不再出现 `batch_select`
  阶段，确认 WEG 路径没有参与计算。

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
| WEG-LIO | `eee_01` | 3981 | 400.7 | 6.15 / 8.85 | 0.63 / 1.00 | 103.4 / 121.8 | 0.247 | 0.749 |
| WEG-LIO | `sbs_01` | 3535 | 356.1 | 4.24 / 7.03 | 0.49 / 0.80 | 87.3 / 96.1 | 0.269 | 0.438 |
| WEG-LIO | `nya_01` | 3943 | 396.9 | 3.87 / 6.17 | 0.47 / 0.76 | 77.1 / 83.8 | 0.255 | 0.503 |

所有序列的回放倍率为 1.0，wall 时间约等于回放时长 + 2 s 的收尾等待。
Super-LIO/WEG-LIO 的进程最大线程数为 23，SE(3)-LIO 为 21（包含 ROS/DDS
线程）；实际 CPU 使用量见“平均/峰值等效核”。

### 5.2 方法汇总

| 方法 | 平均 ATE RMSE (m) | 最大 ATE max (m) | 平均/峰值等效核 | 平均/峰值 RSS (MiB) | StateProcess 平均 (ms) | 每帧 CPU 时间 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Super-LIO | 0.264 | 0.748 | 0.42 / 0.83 | 87.0 / 116.0 | 3.50 | 42.8 |
| SE(3)-LIO | 0.221 | 0.456 | 3.86 / 7.36 | 497.0 / 1132.0 | 47.96 | 387.7 |
| WEG-LIO | 0.257 | 0.749 | 0.53 / 1.00 | 89.3 / 121.8 | 4.75 | 53.7 |

“每帧 CPU 时间”是完整进程 CPU 时间除以处理帧数，包含并行线程开销；
它和节点自报的 wall-clock `StateProcess` 不是同一口径。

真值路径长度分别为 237.1 m（`eee_01`）、202.3 m（`sbs_01`）、160.3 m
（`nya_01`）。排除前 2 s 初始化后，各方法平均 ATE RMSE 变化在 0.002 m
以内，完整数值保存在各运行目录的 `evaluation.json`。

用 `evo_ape` 对 Super-LIO 的 `eee_01` 轨迹做交叉检查得到 ATE RMSE 0.264 m，
与本报告评估器的 0.263 m 一致；本报告主结果统一使用线性插值真值的评估器。

### 5.3 WEG 开关/参数对比

当前主结果关闭 WEG（adaptive-only），使用 `NTU_adaptive.yaml`；WEG-on 的
100/512 和 20/256 结果分别归档在
`test_results/ntu_viral_archive/weg_min100_batch512/` 和
`test_results/ntu_viral_archive/weg_min20_batch256/`。三组使用相同的数据、
回放速度、可靠点云订阅和其余 WEG 配置，只改变 WEG 开关或阈值/批大小；
WEG-on 两组沿用上一轮同一条件下的运行结果。

| 模式 | 平均 ATE RMSE (m) | 最大 ATE max (m) | 平均/峰值等效核 | 平均/峰值 RSS (MiB) | StateProcess 平均 (ms) | 每帧 CPU 时间 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| WEG off（adaptive only） | 0.257 | 0.749 | 0.53 / 1.00 | 89.3 / 121.8 | 4.75 | 53.7 |
| WEG on，100/512 | 0.259 | 1.148 | 0.43 / 0.96 | 90.9 / 120.5 | 3.59 | 43.6 |
| WEG on，20/256 | 0.259 | 0.548 | 0.33 / 0.72 | 91.3 / 122.4 | 2.78 | 33.7 |

逐序列 ATE RMSE (m) 和 StateProcess (ms)：

| 序列 | ATE off | ATE 100/512 | ATE 20/256 | StateProcess off | StateProcess 100/512 | StateProcess 20/256 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `eee_01` | 0.247 | 0.253 | 0.251 | 6.15 | 3.96 | 3.11 |
| `sbs_01` | 0.269 | 0.270 | 0.269 | 4.24 | 3.47 | 2.46 |
| `nya_01` | 0.255 | 0.254 | 0.255 | 3.87 | 3.36 | 2.77 |

关闭 WEG 后，平均 ATE 为 0.257 m，略低于两种 WEG-on 的 0.259 m；最大
ATE 为 0.749 m，优于 100/512 的 1.148 m，但差于 20/256 的 0.548 m。
关闭 WEG 的平均 `StateProcess` 为 4.75 ms，比 100/512 的 3.59 ms 高约
32%，比 20/256 的 2.78 ms 高约 71%；平均等效核数 0.53，也高于两种
WEG-on（0.43 / 0.33）。RSS 基本不变。

在 WEG-on 的两个配置之间，20/256 比 100/512 更快、CPU 更低、最大误差
更小；100/512 的平均 ATE 相同但最大误差更大（`eee_01` 的最大误差出现在
GT 起始后约 2.48 s），`StateProcess` 约增加 29%。当前 adaptive-only 和
20/256 的最大误差都出现在 `eee_01` 约 181 s 处。综合来看，在这组单次
运行中，WEG 主要带来计算量下降（批选择减少了观测计算），而平均精度收益
很小；关闭 WEG 并不能同时改善所有指标。

## 6. 观察

- **精度**：SE(3)-LIO 在三个序列上都是最低 ATE（平均 0.221 m），相对
  Super-LIO 低约 16%，相对当前 WEG-LIO（adaptive only）低约 14%。当前
  WEG-LIO 平均 ATE 0.257 m，略低于 Super-LIO 的 0.264 m 和两种 WEG-on
  的 0.259 m；最大 ATE 0.749 m，优于 100/512 的 1.148 m，但差于 20/256
  的 0.548 m。
- **速度**：按节点自报 `StateProcess`，当前 WEG-LIO（adaptive only）平均
  4.75 ms，比 Super-LIO 的 3.50 ms 慢；WEG-on 100/512 为 3.59 ms，
  WEG-on 20/256 为 2.78 ms，SE(3)-LIO 为 47.96 ms。当前 WEG 每帧 CPU
  时间 53.7 ms，也高于 Super 的 42.8 ms 和两种 WEG-on 的 43.6 / 33.7 ms。
- **CPU**：当前 WEG 平均 0.53 核、峰值 1.00 核，Super 为 0.42 / 0.83，
  WEG-on 100/512 为 0.43 / 0.96，WEG-on 20/256 为 0.33 / 0.72，
  SE(3)-LIO 为 3.86 / 7.36。关闭 WEG 后平均 CPU 使用量反而增加。
  SE(3)-LIO 的 OpenMP 默认 8 线程和更密输入点云（全点 + 0.25 m 最小距离）
  都需要纳入解释。
- **内存**：当前 WEG 峰值约 84–122 MiB，Super 为 80–116 MiB，二者接近；
  WEG-on 与当前 WEG 也基本一致。SE(3)-LIO 峰值 290–1132 MiB，最大值出现
  在 `eee_01`。局部地图规模与输入密度差异是主要影响因素。
- **稳定性**：当前运行都保持了 99.8% 以上帧覆盖；SE(3)-LIO 的输入全部点
  且处理时间较长，但仍以 1.0 倍速完成全部序列。当前 WEG-off 的 timer 中
  没有 `batch_select`，确认 WEG 已关闭；WEG-on 100/512 在 `eee_01` 上有
  一个约 2.48 s 的早期大误差，需关注该异常段。

## 7. 文件与复现

原始结果（日志、逐帧资源、轨迹、评估 JSON、汇总 CSV/Markdown）位于
`test_results/ntu_viral/`，不入 Git。汇总文件为：

- `test_results/ntu_viral/summary.md`
- `test_results/ntu_viral/summary.csv`
- `test_results/ntu_viral/summary.json`

当前 WEG-off（adaptive-only）的 WEG-LIO 结果位于
`test_results/ntu_viral/weg_adaptive_only/`。两次 WEG-on 历史结果分别保存在
`test_results/ntu_viral_archive/weg_min100_batch512/` 和
`test_results/ntu_viral_archive/weg_min20_batch256/`，每个目录中都保存了
对应的 WEG 配置副本；这两个归档目录不在汇总脚本的主结果扫描范围内。

相关工具：

- [benchmark_lio_nodes.py](../../tools/benchmark_lio_nodes.py)：回放 bag、运行单个 LIO、采样资源；
- [evaluate_ntu_viral.py](../../tools/evaluate_ntu_viral.py)：位置 ATE 评估；
- [summarize_ntu_viral.py](../../tools/summarize_ntu_viral.py)：汇总结果。

每个运行目录的命令和参数可以从 `summary.json` 的 `config`/`executable`/
`sent_imu`/`sent_lidar` 等字段复现；节点原始输出在 `node.log`。

## 8. 本次基准的代码改动

- 新增 SE(3)-LIO NTU ROS 2 配置 `src/Location/SE3LIO/ros/ros2/config/ntu.yaml`。
- 新增 WEG-LIO 自适应-only NTU 配置 `src/Location/WEGLIO/config/common/NTU_adaptive.yaml`（`lio.weg.enable: false`）。
- 保留 WEG-on 对比配置 `src/Location/WEGLIO/config/common/NTU_adaptive_weg.yaml`（当前为 `min_eigenvalue 100`、`batch_size 512`）。
- Super-LIO 和 SE(3)-LIO 增加可选的可靠 LiDAR 订阅参数（默认关闭）。
- SE(3)-LIO 增加可选的 `benchmark_timer`，按 `StateProcess` 输出每帧处理时间。
- 新增上述 benchmark/evaluate/summarize 脚本。
- 2027-01-02 对比了 WEG 关闭、WEG-on 20/256 和 WEG-on 100/512 三种配置，
  并重新测量三个序列；当前主结果关闭 WEG，WEG-on 结果已归档。
