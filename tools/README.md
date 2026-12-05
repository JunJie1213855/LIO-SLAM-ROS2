# 工具说明

本目录保存依赖构建、数据发布和转换、HBA 输入导出及地图查看工具。
已保存的大地图默认使用 Open3D 的 `view_global_map.py`。
完整建图、会话录制和优化启动命令见 [Quickstart](../docs/quickstart.md)。

标准离线流程通过 `ros2 launch session_align` 启动对齐、Removert 和 BA。
`solid2ba.py` 可转换旧版 SOLiD 对齐的 TUM 轨迹。
回归测试统一放在 [tests/](../tests/README.md)，测试报告与截图放在 `test_results/`。
已由 SessionAlign 替代的旧 `session_map.py` 命令入口及其专用查看器已移除。

工作区已不包含 GLIM 源码；保留 `glim2lio.py` 用于独立导出已有的 GLIM dump。

以下命令均在工作区根目录执行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
```

## 文件索引

| 文件 | 作用 | 主要输入 → 输出 |
| --- | --- | --- |
| [build_teaserpp.py](build_teaserpp.py) | 编译固定版本的 TEASER++，供 SuperLIO 重定位和 RPGO 可选粗配准使用 | TEASER++ 源码和依赖 → `install/teaserpp/` |
| [plot_observation_count.py](plot_observation_count.py) | 实时显示 SuperLIO 每次 ESKF 增量求解的有效观测数和输入点数 | `/lio/observation/count` → matplotlib 曲线 |
| [nclt_se3_publisher.py](nclt_se3_publisher.py) | 直接发布 NCLT 原始包及 MS25 IMU，供 SE(3)-LIO 使用 | `velodyne_hits.bin` + `ms25.csv` → `/nclt/velodyne_points`、`/nclt/imu`、`/clock` |
| [view_global_map.py](view_global_map.py) | 在 Open3D 全量查看已保存地图，自动居中并按强度着色 | 全局 PCD → 黑色背景、默认不降采样；可选 RViz |
| [rpgo_offline_gui.py](rpgo_offline_gui.py) | 交互选择 Session、矩形选择查询位姿、调参并后台离线校正 | 原 Session → 配置/选区快照 → 新校正地图与图 |
| [rpgo_gui_core.py](rpgo_gui_core.py) | GUI 内部的投影选择、Session 检查和运行快照逻辑，无独立命令 | 位姿和选区 → 精确查询帧列表 |
| [map_viewer_gui.py](map_viewer_gui.py) | `view_global_map.py` 的内部 Open3D GUI 模块，无独立命令入口 | 点云和优化位姿 → 编号圆球、轨迹及交互控件 |
| [session_hba.py](session_hba.py) | 旧版 HBA 手动格式转换与地图导出；当前 HBA/BALM2 已可原生读取 Session | `Scans/` + `optimized_poses.txt` → 旧 HBA 格式 → 全局 PCD |
| [solid2ba.py](solid2ba.py) | 将 SOLiD 对齐结果转换为 HBA、BALM2 输入 | 原 session 局部点云 + 对齐轨迹 → BA 数据目录 |
| [view_ltmapper.py](view_ltmapper.py) | 离线查看统一对齐或旧 LT-SLAM 结果 | 对齐清单或 LT-SLAM YAML、原扫描 → 点云与轨迹窗口 |
| [export_superlio.py](export_superlio.py) | 导出 SuperLIO + RPGO 结果 bag 中的关键帧 | 结果 bag → 世界系 PCD 序列 + TUM 位姿 |
| [glim2lio.py](glim2lio.py) | 导出 GLIM dump 中的地图和轨迹 | GLIM dump → 世界系 PCD、TUM 位姿及可选全局地图 |

## view_global_map.py：查看整体点云地图

完整命令、NCLT/HBA 地图示例、快捷键及在线 RViz/TF 说明见 [可视化指南](../docs/6.visualization.md)。

```bash
python3 tools/view_global_map.py /absolute/path/to/optimized_map.pcd
```

默认直接加载原 PCD 的全部有限坐标点，不降采样、不限制点数，保留 `intensity`。
使用 Open3D 独立窗口，黑色背景并自动将整张地图放入视野。
地图一次加载后直接渲染，不需要启动 ROS 或点云发布器。
`--voxel-size`、`--max-points` 默认均为 0，直接读取原始 PCD，不使用已有预览缓存。

自动读取地图旁的 Session/HBA 优化位姿，以绿色圆球、白色序号和橙色轨迹叠加显示。
左上角可实时修改 `Point size`、`Opacity (alpha)`、圆球半径和序号间隔，并可输入序号定位局部。
默认显示所有圆球，序号从 0 开始并按视角自动避让，放大后显示更多序号；
`Number every N` 只改变文字候选间隔，不减少地图点或位姿。
点击 `Hide settings` 收起面板，`Show settings` 展开；快捷键为 `S`。

```bash
python3 tools/view_global_map.py /absolute/path/to/optimized_map.pcd \
  --point-size 2 --alpha 0.5 --pose-radius 0.5 --label-step 10
```

上述参数依次为点尺寸（像素）、点云不透明度（0–1）、位姿圆球半径（米）、序号间隔。
`--poses FILE` 可指定同一地图坐标系下的位姿，`--pose-format auto|kitti|tum|hba` 指定格式；
`--no-poses` 只显示点云。自动查找及 HBA 坐标恢复规则见可视化指南。

鼠标左键拖动旋转、滚轮缩放、Ctrl + 拖动平移；`R` 恢复全图视角、`T` 俯视，
`I` 按强度着色、`H` 按高度着色、`Q` 关闭。强度色标由低到高为蓝、青、绿、黄、红，
默认按 2%–98% 分位数拉伸，抑制离群值；原始点强度不变。
不包含强度的 PCD 使用 `--color-by height`。

需要采样预览时显式指定 `--voxel-size 1 --max-points 500000`；
此时预览缓存在原地图旁的 `view_cache/`，原始 PCD 不变。
`--check-only` 检查加载、着色和位姿数量；`--screenshot /tmp/map.png` 渲染三维场景后退出，不含 GUI 控件和序号文字。
Open3D 需要 Python `open3d`、NumPy、SciPy、PyYAML 及支持图形渲染的桌面环境。

原 RViz 入口保留为 `--viewer rviz`，该模式需要先加载工作区环境，帧率限制为 5 FPS；
关闭窗口会同时停止对应的 PCD 发布器。

前端的 100 秒累积视图仅是局部预览；
本工具读取保存的全局地图，不受该时间窗口及 RPGO 在线地图显示帧数上限影响。

## rpgo_offline_gui.py：交互式离线 RPGO

```bash
python3 tools/rpgo_offline_gui.py
# 可选：直接加载 Session
python3 tools/rpgo_offline_gui.py --session /absolute/path/to/session
```

选择 Session 后，用 `Box Add / Remove / Replace` 矩形选择多个查询位姿，在左上角折叠面板调整
算法、TEASER++、检索、GICP 质量和 PCM 门限，再点 `Run selected`。后台运行支持取消，完成后切换原始/校正结果。
默认全量显示点云；选区只限制查询帧，历史检索仍覆盖整个 Session。
`--config-root` 指定配置根目录，`--binary` 指定原生补检程序，`--output-root` 指定运行根目录。
每轮独立生成配置和帧号快照，不修改源 Session。完整操作见 [可视化指南](../docs/6.visualization.md#交互式离线-rpgo-gui)。

## plot_observation_count.py：实时观测数量

加载编译后的工作区环境，在前端启动前或运行期间打开曲线：

```bash
source install/setup.sh
/usr/bin/python3 tools/plot_observation_count.py \
  --topic /lio/observation/count --history 2000 --refresh-ms 100
# 编译安装后同样可以使用：
ros2 run super_lio_slam plot_observation_count.py
```

依赖 ROS 2 `rclpy`、工作区生成的 `ObservationCount` 消息、matplotlib 和可用的桌面图形后端。蓝线为每轮真正累加到信息矩阵/负梯度中的点到面观测数；灰色虚线为该帧降采样后的输入点数，不统计 IMU 先验。每次迭代单独显示，提前收敛后没有后续样本，空扫描不产生虚构的零值迭代。

`--history` 控制内存中的样本上限，`--refresh-ms` 仅控制绘图刷新间隔；ROS 接收由独立线程处理。横轴为收到的增量序号，标题显示扫描时间、扫描序号及迭代序号。传感器时间回退或扫描序号回退时清空旧曲线；关闭窗口或 Ctrl-C 退出。

## build_teaserpp.py：编译重定位依赖

首次准备工作区，或删除 `build/`、`install/` 后重新构建时运行：

```bash
git submodule update --init --recursive
python3 tools/build_teaserpp.py --jobs 1
colcon build --executor sequential
source install/setup.sh
```

- `--jobs`：编译并行数，默认 `1`。
- `--offline`：只使用已有的固定版本依赖；依赖缺失时直接报错。

脚本检查 TEASER++ 及其依赖的版本和工作区状态，构建目录为 `build/teaserpp/`，依赖源码位于 `build/teaserpp_vendor/`，安装目录为 `install/teaserpp/`。首次获取依赖需要联网。

TEASER++ 用于 SuperLIO 参考地图重定位和 RPGO 的可选回环初值补救，不参与 SOLiD 描述子计算。
RPGO 的运行时开关为 `enable_teaserpp`，编译开关为 `RPGO_WITH_TEASERPP`，见 [RPGO README](../src/RPGO/README.md#可选-teaser-初值补救)。

## solid2ba.py：SOLiD → HBA / BALM2

依赖 Python NumPy、SciPy。输入必须同时保留原 session 的局部关键帧点云和多会话对齐后的轨迹；仅有对齐轨迹目录不足以完成转换。

默认输入结构：

```text
solid_results/
├── firstpart/
│   ├── Scans/000000.pcd ...
│   └── times.txt
├── secondpart/
│   ├── Scans/000000.pcd ...
│   └── times.txt
└── aligned/
    ├── firstpart_aligned_tum.txt
    └── secondpart_aligned_tum.txt
```

```bash
SOLID_ROOT="/path/to/solid_results"
python3 tools/solid2ba.py \
  --input "$SOLID_ROOT" \
  --output "$SOLID_ROOT/ba_input_new" \
  --sessions firstpart secondpart \
  --order timestamp
```

如果原 session 和对齐轨迹位于其他位置，例如关闭单会话回环后的结果：

```bash
SOLID_ROOT="/path/to/solid_results"
python3 tools/solid2ba.py \
  --input "$SOLID_ROOT/recorded_no_loop" \
  --aligned-dir "$SOLID_ROOT/aligned_no_single_loop" \
  --output "$SOLID_ROOT/ba_input_no_loop_new" \
  --sessions firstpart secondpart \
  --order timestamp
```

按实际目录修改参数。输出目录必须不存在。

| 参数 | 含义 | 默认值 |
| --- | --- | --- |
| `--input` | 包含各 session 子目录的根目录 | 必填 |
| `--output` | 新建的 BA 输出根目录 | 必填 |
| `--aligned-dir` | 存放 `<session>_aligned_tum.txt` 的目录 | `INPUT/aligned` |
| `--sessions` | 要转换的 session 名称及拼接顺序，以空格分隔 | 自动识别轨迹，按名称排序 |
| `--format` | `both`、`hba` 或 `balm2` | `both` |
| `--order` | `session` 按会话拼接；`timestamp` 按时间交错排列 | `session` |

`timestamp` 适用于共享时间基准的会话，上述 Unitree 示例用于同次录制拆分且时间重叠的数据。不同日期或时钟的会话应保留默认顺序，并检查拼接边界的空间连续性；脚本不会自动规划相邻帧顺序。

默认输出：

```text
ba_input_new/
├── hba/
│   ├── pcd/000000.pcd ...
│   ├── pose.json
│   └── pose_initial.json
├── balm/datas/benchmark_realworld/
│   ├── full0.pcd ...
│   └── alidarPose.csv
└── frame_manifest.json
```

- HBA 的 `pose.json` 是纯文本，每行 `tx ty tz qw qx qy qz`，不是 JSON 语法；`pose_initial.json` 是初值备份。
- BALM2 的 `alidarPose.csv` 每个位姿占四行，逗号分隔；按当前实验读取器约定，矩阵 `(3,3)` 存时间戳。
- `frame_manifest.json` 保存新索引与原 session、帧号、时间戳之间的对应关系。

脚本校验帧数、时间戳、四元数及点云文件是否存在，复制点云并保持局部坐标。它不执行 BA，也不去重或删除失效点。HBA 的 `data_path` 指向输出下的 `hba/`，BALM2 的 `file_path` 指向 `balm/`；启动命令见 [Quickstart](../docs/quickstart.md#已有-solid-结果直接运行-ba)。

## export_superlio.py：结果 bag → PCD + TUM

依赖 NumPy、ROS 2 Python 环境及结果 bag 使用的关键帧消息接口。先加载工作区环境：

```bash
source install/setup.sh
/usr/bin/python3 tools/export_superlio.py \
  --bag /path/to/rpgo_result_bag \
  --out /path/to/lio_export
```

- `--bag`：ROS 2 sqlite3 结果 bag 目录，包含 `/lio_slam/keyframe` 和 `/lio_slam/path`。
- `--out`：新建的输出目录，不能已存在。

脚本使用最后一条优化轨迹，按时间戳匹配关键帧，将局部点云转换到 `map` 坐标系，输出：

```text
lio_export/
├── clouds/000000.pcd ...
├── poses.txt
└── export_manifest.json
```

`poses.txt` 为 TUM 格式：`timestamp tx ty tz qx qy qz qw`。这是 SuperLIO + RPGO 的结果导出工具，输入不是原始传感器 bag，也不是 SOLiD session。其世界系点云不能替代 `solid2ba.py` 所需的局部点云。

## glim2lio.py：GLIM dump → 地图和轨迹

依赖 NumPy、Open3D。

```bash
python3 tools/glim2lio.py \
  --dump /path/to/merged_glim_dump \
  --out /path/to/merged_export \
  --global-cloud \
  --global-voxel-size 0.2
```

| 参数 | 说明 |
| --- | --- |
| `--dump`、`--out` | 输入 dump 和输出目录，均必填；建议使用新输出目录 |
| `--voxel-size` | 每个子图输出点云的降采样体素边长，默认 `0`，即关闭 |
| `--ascii` | 输出 ASCII PCD，默认二进制 |
| `--global-cloud` | 额外导出整幅世界系地图 `merged.pcd` |
| `--global-voxel-size` | 全局地图体素边长，默认沿用 `--voxel-size` |
| `--force` | 允许覆盖已有输出目录 |

输出包含：

- `clouds/`：每个子图一张世界系 PCD。
- `poses.txt`：子图级 TUM 位姿，与 `clouds/` 一一对应。
- `frames.txt`：dump 内逐帧 TUM 轨迹，不与子图点云一一对应。
- `glim2lio_manifest.json`：导出记录。
- `merged.pcd`：仅使用 `--global-cloud` 时生成，可作为 SuperLIO 参考地图。

GLIM 子图内的点云已经合并、降采样，此工具无法恢复原始逐帧扫描。

## 数据处理入口

- NCLT 原始数据：`nclt_se3_publisher.py` → SE(3)-LIO + RPGO → Session 与全局地图。
- 单个 RPGO Session：HBA/BALM2 launch 的 `session_dir` 原生读取 → 新目录中的优化位姿与 XYZI 地图，见 [BA 指南](../docs/4.lidar_mapba.md)。`session_hba.py` 保留为旧流程兼容工具。
- 多会话对齐、Removert 更新及 BA：使用 `ros2 launch session_align` 的阶段入口。
- 已保存的大地图：`view_global_map.py` → Open3D 全量显示。
- 旧 SuperLIO 结果 bag 或已有 GLIM dump：分别通过 `export_superlio.py`、`glim2lio.py` 导出。

各 Python 工具均可通过 `python3 tools/<文件名>.py --help` 查看参数。
