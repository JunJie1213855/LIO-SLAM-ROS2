# 工具说明

本目录保存依赖构建、NCLT 数据发布、地图查看和交互式离线 RPGO 工具。
下面命令均在工作区根目录执行：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
```

完整建图流程见 [Quickstart](../docs/quickstart.md)，显示操作见 [可视化指南](../docs/6.visualization.md)。
回归测试位于 [tests/](../tests/README.md)，测试输出与截图位于 `test_results/`。

## 文件索引

```text
- tools/
  - core/                    # 应用实现和共享模块
  - configs/metrics.yaml     # 在线指标曲线的显示配置
  - nclt_se3_publisher.py    # 发布 NCLT 数据
  - online_view_metrics.py   # 在线观测数量和 DALIO 最小特征值曲线
  - benchmark_lio_nodes.py   # 回放单个 LIO 节点并采集速度/内存/CPU
  - evaluate_ntu_viral.py    # NTU-VIRAL 位置 ATE 评估
  - summarize_ntu_viral.py   # 汇总 NTU-VIRAL 各方法结果
  - rpgo_offline_gui.py      # 离线 RPGO GUI
  - view_global_map.py       # 全局地图查看
  - README.md
```

可直接运行的入口：

| 脚本 | 功能 | 输入 → 输出 |
| --- | --- | --- |
| [view_global_map.py](view_global_map.py) | 统一选择 Open3D、Iridescence、Rerun 或 RViz 查看地图 | 全局 PCD、可选位姿 → 地图窗口；Rerun 可保存 `.rrd` |
| [online_view_metrics.py](online_view_metrics.py) | 按 YAML 配置实时查看 SuperLIO 的有效观测数和 DALIO 最小特征值 | 配置 + 消息话题 → 时间轴曲线窗口 |
| [rpgo_offline_gui.py](rpgo_offline_gui.py) | 选择 Session、框选补检帧、调整阈值并运行离线 RPGO | 原 Session → 配置/选区快照及新优化结果 |
| [nclt_se3_publisher.py](nclt_se3_publisher.py) | 发布 NCLT 原始雷达包、MS25 IMU 和仿真时钟 | `velodyne_hits.bin`、`ms25.csv` → ROS 2 话题 |
| [benchmark_lio_nodes.py](benchmark_lio_nodes.py) | 回放只读 ROS 2 SQLite bag，启动一个 LIO 可执行文件并采样其速度、内存和 CPU | bag + 配置 + 可执行文件 → `summary.json`、`trajectory.tum`、`resources.csv` |
| [evaluate_ntu_viral.py](evaluate_ntu_viral.py) | 用 LEICA 位置真值评估 NTU-VIRAL 轨迹 | trajectory TUM + `ground_truth.csv` → `evaluation.json` |
| [summarize_ntu_viral.py](summarize_ntu_viral.py) | 汇总 NTU-VIRAL 各方法/序列的精度与资源结果 | 结果目录 → `summary.csv`、`summary.md` |

内部模块，通过上面的入口使用，无独立命令入口：

| 模块 | 功能 |
| --- | --- |
| [global_map.py](core/global_map.py) | 全局地图查看、PCD 和位姿读取、着色与采样 |
| [map_viewer_gui.py](core/map_viewer_gui.py) | Open3D 渲染、圆球、轨迹、编号和交互 LOD |
| [map_viewer_iridescence.py](core/map_viewer_iridescence.py) | Iridescence 渲染与可折叠 ImGui 显示面板 |
| [map_viewer_rerun.py](core/map_viewer_rerun.py) | Rerun 窗口与 `.rrd` 记录导出 |
| [rpgo_offline.py](core/rpgo_offline.py) | 离线 RPGO 窗口、交互选帧和后端任务执行 |
| [rpgo_gui_core.py](core/rpgo_gui_core.py) | Session 校验、矩形投影选帧、运行快照和后端命令生成 |
| [rpgo_gui_i18n.py](core/rpgo_gui_i18n.py) | 离线 RPGO 中英文切换与中文字体 |
| [rpgo_gui_log.py](core/rpgo_gui_log.py) | 接收和拒绝日志解析、原因说明与回环数量统计 |

## 查看地图：view_global_map.py

默认使用 Open3D，黑色背景、自动居中、按强度着色；读取原 PCD 的全部有限坐标点，
不默认降采样、不限制点数。自动读取与 PCD 同目录的 `optimized_poses.txt`，
以圆球、轨迹和帧号显示。三个桌面查看器共用点云读取、位姿读取和强度配色逻辑。

### 同一地图对比三个后端

```bash
SESSION=/absolute/path/to/session
MAP="$SESSION/optimized_map.pcd"

python3 tools/view_global_map.py "$MAP" --viewer open3d --label-step 10
python3 tools/view_global_map.py "$MAP" --viewer iridescence --label-step 10
python3 tools/view_global_map.py "$MAP" --viewer rerun --label-step 10
```

建议关闭前一个窗口后再打开下一个，保持窗口大小、点尺寸、alpha 和编号间隔接近。
`--label-step 10` 只减少编号文字，不减少圆球、轨迹或点云。

| 后端 | 窗口内操作 |
| --- | --- |
| Open3D | 左上角面板调整点尺寸、alpha、圆球半径和编号间隔，支持帧号定位、显示开关与 LOD |
| Iridescence | 左上角 ImGui 面板调整点尺寸、alpha、着色和显示开关，支持编号间隔、重置/俯视；标题栏三角可收起 |
| Rerun | 原生实体树和右侧属性面板；地图为 `world/map`，圆球、轨迹、编号可分别控制显示；当前 alpha 通过启动参数设置 |

Open3D 快捷键：`R` 重置、`T` 俯视、`I` 强度着色、`H` 高度着色、`S` 收起/展开设置、`Q` 关闭。
这些快捷键不代表另外两个后端的操作方式。完整差异见 [查看器对比](../docs/6.visualization.md#open3d--iridescence--rerun-对比)。

### 显示参数

```bash
python3 tools/view_global_map.py "$MAP" \
  --point-size 2 --alpha 0.5 --pose-radius 0.5 --label-step 10
```

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `pcd` | 必填 | 全局地图 PCD 路径 |
| `--viewer` | `open3d` | `open3d`、`iridescence`、`rerun` 或 `rviz` |
| `--color-by` | `intensity` | 按 `intensity` 或 `height` 着色；无强度字段时使用 `height` |
| `--dynamic-pcd FILE` | 自动查找 | 动态点图层 PCD；未指定时自动读取主 PCD 同目录的 `dynamic_points.pcd` |
| `--no-dynamic` | 关闭 | 不加载同目录的 `dynamic_points.pcd` |
| `--point-size` | `1.0` | 桌面查看器的点尺寸，按屏幕直径设置；抗锯齿与 DPI 可能造成视觉差异 |
| `--alpha` | `1.0` | 点云不透明度，范围 0–1；Rerun 写入 RGBA 颜色 |
| `--poses FILE` | 自动查找 | 指定与地图同坐标系的位姿文件 |
| `--pose-format` | `auto` | 自动识别 KITTI 或 TUM。HBA 七列位姿需显式指定 `hba` |
| `--no-poses` | 关闭 | 只显示点云，不读取位姿；与 `--poses` 互斥 |
| `--pose-radius` | `0.5` | 位姿圆球半径，米 |
| `--label-step` | `1` | 每隔 N 个位姿显示编号；帧号从 0 开始 |
| `--check-only` | 关闭 | 加载、着色并输出点数/位姿等信息，不打开窗口 |
| `--screenshot FILE` | 空 | 仅 Open3D：保存三维场景 PNG 后退出，不包含 GUI 控件和序号文字 |
| `--voxel-size` | `0` | 显式采样预览的体素边长，米；0 表示关闭 |
| `--max-points` | `0` | 显式预览点数上限；0 表示不限制 |
| `--rerun-save FILE` | 空 | 仅 Rerun：保存新 `.rrd` 文件，替代打开窗口 |
| `--frame` | `map` | 显示坐标系名称；RViz 的 Fixed Frame |
| `--interval-ms` | `5000` | RViz 点云发布间隔，毫秒 |

强度色标由低到高为蓝、青、绿、黄、红，按 2%–98% 分位数拉伸，原始强度不变。
只有显式设置 `--voxel-size` 或 `--max-points` 时才生成采样预览，缓存位于地图旁的 `view_cache/`。

### 静态 / 动态图层

FreeDOM 离线结果同时保存 `static_map_point.pcd` 和 `dynamic_points.pcd`。
查看静态地图时，只要动态文件在同一目录，`view_global_map.py` 会自动加载它：

```bash
python3 tools/view_global_map.py \
  maps/urbannav/freedom_offline/static_map_point.pcd
```

动态点固定显示为红色，静态点继续按强度或高度着色。Open3D 和 Iridescence
面板提供 `Static points` / `Dynamic points (red)` 独立显示开关；Rerun 在实体树中
提供 `world/map` 和 `world/dynamic`；RViz 增加 `Dynamic points (red)` 点云显示。
可显式指定动态图层，或用 `--no-dynamic` 只查看世界/静态地图：

```bash
python3 tools/view_global_map.py "$MAP" \
  --dynamic-pcd /absolute/path/to/dynamic_points.pcd
python3 tools/view_global_map.py "$MAP" --no-dynamic
```

### Open3D 交互 LOD

```bash
python3 tools/view_global_map.py "$MAP" --viewer open3d --lod \
  --lod-max-points 500000 --lod-idle-ms 300
```

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--lod` | 关闭 | 开启两级交互 LOD；也可在面板中开关 |
| `--lod-max-points` | `500000` | 旋转、平移或缩放时的显示点数上限；可降到 `200000` |
| `--lod-idle-ms` | `300` | 相机停止变化后恢复全量的等待时间，毫秒 |

这是交互低分辨率、静止全量恢复的基础 LOD，未实现按距离分块的八叉树 LOD。
交互期间暂时隐藏编号，停止后恢复；圆球和轨迹保留，原始 PCD 不变。
面板显示当前 `LOD: interactive` 或 `LOD: full`，显示副本首次启用时构建并缓存。
如果另行指定了采样预览参数，静止时恢复的是该预览已加载的全部点。
未指定采样预览参数时，静止恢复原 PCD 的全部有限点。

### Rerun 保存记录

```bash
python3 tools/view_global_map.py "$MAP" --viewer rerun \
  --label-step 10 --rerun-save /absolute/path/to/new_map.rrd
python3 -m rerun /absolute/path/to/new_map.rrd
```

输出文件必须尚不存在。记录包含地图、位姿圆球、轨迹、编号及初始视图布局。

### 依赖与 RViz

三个桌面入口都依赖 Python Open3D、NumPy、SciPy 和 PyYAML；
Iridescence/Rerun 额外需要各自的 Python 包：

```bash
python3 -m pip install open3d numpy scipy pyyaml
python3 -m pip install pyridescence rerun-sdk
```

打开桌面窗口需要可用的图形环境；`--check-only` 和 Rerun 记录导出可不打开窗口。
RViz 入口需要加载 ROS 工作区：

```bash
source install/setup.bash
python3 tools/view_global_map.py "$MAP" --viewer rviz
```

RViz 配置帧率为 5 FPS；关闭窗口会停止该工具启动的点云发布器。
地图查看器读取保存的全局地图，不受前端局部累积窗口或 RPGO 在线地图显示帧数上限影响。

## 在线观测指标：online_view_metrics.py

SuperLIO 运行时，在另一个已加载工作区的终端中执行：

```bash
source install/setup.bash
python3 tools/online_view_metrics.py
```

默认读取 [configs/metrics.yaml](configs/metrics.yaml)。当前配置订阅 `/lio/observation/count`，每个接收样本对应一次 ESKF 迭代：上图为有效点到面观测数（DALIO 下为方向投影前的关联数）和输入点数，下图为 DALIO 最小特征值。普通 `Observe()` 路径发布 `NaN`，因此关闭 DALIO 时下方曲线留空。当前配置的 DALIO 参考线为 60，应与实际使用的 `lio.dalio.min_eigenvalue` 保持一致。

配置分为四部分：

| 配置段 | 主要字段 | 含义 |
| --- | --- | --- |
| `display` | `enabled`、`title`、`figure_size`、`share_x`、`x_label` | 是否打开曲线窗口、标题、尺寸和共享横轴 |
| `time` | `axis`、`scan_id`、`history`、`window_s`、`refresh_ms` | 时间戳字段、回退判断字段、保留时间点数量、滑动窗口秒数和刷新间隔 |
| `regions` | `id`、`enabled`、`title`、`ylabel`、`ylim`、`threshold`、`grid`、`legend` | 子图区域；列表顺序即从上到下的显示顺序 |
| `metrics` | `name`、`enabled`、`region`、`topic`、`type`、`field`、`label`、颜色和线型 | 每条曲线对应的消息话题、字段和显示区域 |

`display.enabled: false` 不打开 matplotlib 窗口，改为按 `refresh_ms` 在终端打印最新值；`regions[].enabled` 和 `metrics[].enabled` 分别关闭整个子图或单条曲线。阈值线由所在区域的 `threshold.value` 控制，设置为 `null` 或 0 可隐藏。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--config` | `tools/configs/metrics.yaml` | 配置文件路径 |
| `--topic` | 配置值 | 覆盖所有曲线的单一消息类型话题 |
| `--history` | 配置值 | 覆盖 `time.history` |
| `--window` | 配置值 | 覆盖 `time.window_s`；0 显示全部保留样本 |
| `--refresh-ms` | 配置值 | 覆盖 `time.refresh_ms` |
| `--eigen-threshold` | 配置值 | 覆盖所有已配置区域的阈值；0 隐藏阈值线 |

同一话题内的多条曲线共享时间起点；不同话题各自从本话题的首个样本计时。时间戳或 `scan_id` 回退时会清空当前话题的曲线并重置时间起点。脚本需要 `rclpy`、matplotlib、PyYAML；交互窗口还需要可用的图形后端。修改消息后须重新构建并 source 工作区，修改 YAML 后重新启动脚本即可。

## 离线补检：rpgo_offline_gui.py

```bash
python3 tools/rpgo_offline_gui.py

# 直接加载已有 Session，并启用交互 LOD
python3 tools/rpgo_offline_gui.py \
  --session "$PWD/maps/nclt/2012-02-02_solid_bGRCTo/session" --lod
```

GUI 默认加载 RPGO 的 pybind11 模块。编译依赖 `pybind11-dev`、`python3-dev`，运行依赖 Open3D、NumPy、SciPy、PyYAML。使用与 RPGO 构建时一致的 Python 运行 GUI。
后端构建与 KISS-Matcher 配置见 [RPGO README](../src/RPGO/README.md)。

1. 点击“浏览 / Browse”直接选择含 `session.yaml` 的 Session 目录。
2. 按 `T` 切换俯视，使用“框选添加 / Box Add”选择多个补检区域；可移除、替换、撤销或按帧号添加。
3. 调整精配准算法、粗配准方法、描述子检索、GICP 质量与 PCM 阈值，点击“运行补检 / Run selected”。
4. 右侧独立日志面板显示进度：接收及原因绿色，拒绝及原因红色；配准通过但 PCM 未选中也算拒绝。
5. 完成后查看校正前后结果。后台任务支持取消，左右面板可分别收起；左上角可切换中文/英文。

选区只限制补检查询帧，历史候选仍覆盖整个 Session。即使启用 LOD，框选仍使用全部位姿。
面板统计插入时的接收数、拒绝候选数；完成后显示最终新增接收数和全部有效回环数。
“启用 PCM 筛选 / Enable PCM”可选：开启使用 Kimera PCM，关闭使用 iSAM2 + Huber，
关闭时 PCM 阈值置灰，配准质量检查仍保留；初始状态沿用加载的配置。
后续 PCM 筛选可能改变已有回环，因此插入时接收数与最终接收数可能不同。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--session` | 空 | 启动后直接加载的 Session；空时通过界面选择 |
| `--viewer` | `open3d` | 主窗口初始渲染后端，可在界面切换到 `iridescence`（需要 `pyridescence`） |
| `--language` | `zh` | 初始语言 `zh` / `en`，运行中也可切换 |
| `--config-root` | `src/RPGO/config` | 配置根目录 |
| `--binary` | 空 | 指定 `rpgo_session_recheck`，改用每轮启动 CLI 的兼容模式 |
| `--output-root` | `test_results/rpgo_gui_runs` | 运行输出根目录，每次新建独立运行子目录 |
| `--lod` | 关闭 | 开启交互 LOD，静止恢复全量 |
| `--lod-max-points` / `--lod-idle-ms` | `500000` / `300` | 交互点数预算和静止恢复延时 |

同一个 Session 的连续补检复用 C++ 优化器、描述子和已缓存的扫描。修改 PCM 或图噪声参数后，从上次保存的图恢复求解器。取消或发布失败会保留上一份结果。每次运行保存配置、`query_ids.txt`、`job.json` 和 `backend.log`，可在 `summary.yaml` 查看 `reused_optimizer`、`reused_descriptors` 和 `scan_cache_hits`。

校正前后默认复用同一批局部扫描采样点，总量最多 100 万，只替换用于重投影的位姿。勾选 **对比时显示全量地图** 可查看全量，勾选 **导出校正地图** 可保存 PCD。
`result/` 是可直接用于对齐和 BA 的 Session，包含 `Scans/`、源数据已有的 `SCs/` 或 `SOLiDs/`、校正位姿、原始里程计、时间戳和 `posegraph.g2o`。
同目录保存 `summary.yaml`、`candidates.csv`、`registration.log`，选择导出地图时额外生成 `optimized_map.pcd`。输出位于源 Session 外。
中文字体使用系统 Noto CJK，缺失时可安装 `sudo apt install fonts-noto-cjk`。
完整操作与快捷键见 [离线 RPGO GUI](../docs/6.visualization.md#交互式离线-rpgo-gui)。

## NCLT 数据发布：nclt_se3_publisher.py

```bash
source install/setup.bash
python3 tools/nclt_se3_publisher.py \
  --dataset-root /home/ros/dataset/NCLT --date 2012-02-02 --rate 1.0
```

读取 `<date>_vel/<date>/velodyne_hits.bin` 与 `<date>_sen/<date>/ms25.csv`，
发布 `/nclt/velodyne_points`、`/nclt/imu`、`/clock`，无需预先转换 rosbag。
雷达包保留原始时间，坐标变换须与 SE(3)-LIO 的 NCLT 配置配套；节点使用 `use_sim_time:=true`。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--dataset-root` | `/home/ros/dataset/NCLT` | 数据集根目录 |
| `--date` | 必填 | 数据日期，例如 `2012-02-02` |
| `--rate` | `0.5` | 播放倍率，1 为原速；处理跟不上时降低倍率 |
| `--scan-period` | `0.1` | 组帧周期，秒；有效范围 `(0, 0.1]` |
| `--start-offset` | `0` | 从序列起点跳过的时间，秒 |
| `--max-frames` | `0` | 最多发布的扫描帧数；0 表示整段 |
| `--startup-delay` | `3` | 发布开始前等待时间，秒 |

发布器不启动 LIO 或 RPGO；完整前后端命令见 [Quickstart](../docs/quickstart.md)。

## LIO 资源/精度基准：benchmark_lio_nodes.py

`benchmark_lio_nodes.py` 以只读方式读取单个 SQLite ROS 2 bag，按时间戳回放选定的
IMU/点云话题，启动一个独立 LIO 可执行文件，并采样该进程的 CPU、RSS/HWM 和线程数。
节点日志、轨迹和资源曲线分别写入 `node.log`、`trajectory.tum`、`resources.csv`，
汇总指标写入 `summary.json`。

```bash
source install/setup.bash
python3 tools/benchmark_lio_nodes.py \
  --executable install/super_lio_slam/lib/super_lio_slam/super_lio_node \
  --bag /home/ros/dataset/NTU-VIRAL/eee_01/eee_01 \
  --config src/Location/SuperLIO/config/common/NTU.yaml \
  --odom-topic /lio/odom \
  --extra-param lio.eva.timer:=true \
  --extra-param lio.ros.reliable_lidar:=true \
  --rate 1.0 --node-log-level warn \
  --output test_results/ntu_viral/superlio_fixed/eee_01
```

SE(3)-LIO 使用 `/local/odometry`，并可用 `--extra-param lidar_reliable:=true
--extra-param benchmark_timer:=true` 开启可靠点云订阅和 `StateProcess` 计时。
WEG-LIO 使用 `/lio/odom`；当前 NTU 自适应-only 配置为
`config/common/NTU_adaptive.yaml`（`lio.weg.enable: false`），WEG-on 对比配置为
`config/common/NTU_adaptive_weg.yaml`。
`evaluate_ntu_viral.py` 按 LEICA 位置真值计算位置 ATE；`summarize_ntu_viral.py`
汇总各序列/方法到 `summary.csv`、`summary.md`。完整 NTU-VIRAL 实验见
[实验报告](../docs/experient/ntu_viral_experiment.md)。

## HBA / BALM2 与多会话处理

HBA 和 BALM2 已支持通过 `session_dir` 原生读取 `Scans/` 与 `optimized_poses.txt`，
不需要 `tools/` 中的转换脚本。参数和执行命令见 [BA 指南](../docs/4.lidar_mapba.md)、
[HBA README](../src/BA/HBA/README.md)、[BALM2 README](../src/BA/BALM/README.md)。
多会话对齐、动态点移除与 BA 串联流程使用 [SessionAlign](../src/Lifelong/SessionAlign/README.md)。

各可运行入口均支持 `python3 tools/<脚本名>.py --help`；内部模块由入口自动加载。

### R3LIVE 兼容回放

`play_r3live.py` 读取转换后的 ROS2 sqlite3 bag，将旧 `livox_ros_driver/msg/CustomMsg` 按相同 CDR 字段布局发布成 `livox_ros_driver2/msg/CustomMsg`，同时回放 `/livox/imu` 和 `/clock`。原始 bag 保持在读取模式。仅发布 LIO 使用的两路传感器数据。

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
python3 tools/play_r3live.py --bag /home/ros/dataset/R3Live/degenerate_seq_00 --rate 1.0
```

`--rate` 控制回放倍率，`--duration` 可限制回放的数据时间长度。节点应开启 `use_sim_time`。本机这份 R3LIVE 转换数据的 IMU 加速度已为 m/s²，Super-LIO 使用 `lio.sensor.imu_type: 0`。SE(3)-LIO 对应配置为 `src/Location/SE3LIO/ros/ros2/config/r3live.yaml`，其外参沿用项目 Super-LIO R3LIVE 配置。

## ELitePP 保留点与删除点对比

桌面 Iridescence 查看器直接接收某一轮输出目录或其中的 `lifelong_map.pcd`：

```bash
python3 tools/view_elitepp_map.py maps/LiLOC/elitepp/run_20261221_abc_01/output/session-C
```

绿色为已保存的累计静态地图，红色为本轮累计分类删除的点，可独立开关；轨迹、点大小、透明度和高度着色可调整。默认全量显示，使用 `--voxel-size 0.2` 可降低显示密度。高度模式会替代红绿分类颜色。

新版流水线保存 `lifelong_removed.pcd`，查看器可直接加载当次真实删除点。旧输出没有保存删除点，因此查看器通过输出根目录的 `config.yaml`、当前会话原始扫描、已对齐位姿、上一轮累计地图和 `lifelong_vrm.npz` 重建分类，不重新配准或计算体素统计；对照保存的保留点数量和坐标进行校验；若不一致会打印警告。旧输出的红色图层始终标为 `RECONSTRUCTED`，只能作为重建诊断，不能当作当次原始删除记录。绿色层始终使用已保存地图。源数据和算法版本需保持一致；相对路径配置需从原运行目录启动。重建会消耗计算资源，原始文件和输出均不修改。

红色只表示当前轮分类删除点，并非此前所有轮次删除点的并集；例如 C 轮使用上一轮保留地图加 C 的观测，不含 A/B 轮已删除且未保留的点。ELitePP 默认输出不保留强度，不能据此显示真实强度着色。
