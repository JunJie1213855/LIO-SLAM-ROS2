# 工具说明

本目录提供依赖编译、SuperLIO 观测数量实时可视化、SOLiD 到 BA 的输入转换，以及外部 LIO 与 GLIM dump 之间的格式转换。完整建图、会话录制和优化启动命令见 [Quickstart](../docs/quickstart.md)。

`session_map.py` 通过统一清单接入 SOLiD 和 LT-SLAM 的对齐结果。`solid2ba.py` 用于直接转换旧版 SOLiD 对齐的 TUM 轨迹。Removert 用法见 [功能包 README](../src/Lifelong/LT-Mapper/ltremovert/README.md)。统一对齐后的 Removert 与 BA 用法见 [Quickstart 四阶段流程](../docs/quickstart.md#二unitree-四阶段流程)。GLIM 已移至 `src/Lifelong/glim`，但 `lio2glim.py` 的源码定位仍使用旧 `src/glim`，相关转换示例需先适配此定位逻辑后再执行。

以下命令均在工作区根目录执行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
```

## 文件索引

| 文件 | 作用 | 主要输入 → 输出 |
| --- | --- | --- |
| [build_teaserpp.py](build_teaserpp.py) | 编译固定版本的 TEASER++，供 SuperLIO 参考地图重定位使用 | TEASER++ 源码和依赖 → `install/teaserpp/` |
| [plot_observation_count.py](plot_observation_count.py) | 实时显示 SuperLIO 每次 ESKF 增量求解的有效观测数和输入点数 | `/lio/observation/count` → matplotlib 曲线 |
| [solid2ba.py](solid2ba.py) | 将 SOLiD 对齐结果转换为 HBA、BALM2 输入 | 原 session 局部点云 + 对齐轨迹 → BA 数据目录 |
| [view_ltmapper.py](view_ltmapper.py) | 离线查看统一对齐或旧 LT-SLAM 结果 | 对齐清单或 LT-SLAM YAML、原扫描 → 点云与轨迹窗口 |
| [view_removert.py](view_removert.py) | 查看 HD、LD、四种变化分类和更新地图 | Removert 输出目录或 `update.yaml` → Open3D 图层窗口 |
| [view_ba.py](view_ba.py) | 切换对比 BA 前后的地图和轨迹 | BA 输出目录或 `ba.yaml` → Open3D 对比窗口 |
| [session_map.py](session_map.py) | 用 Removert 更新地图并用 HBA/BALM2 优化 | 对齐清单 → 更新地图、稳定观测、BA 位姿和最终 PCD |
| [export_superlio.py](export_superlio.py) | 导出 SuperLIO + RPGO 结果 bag 中的关键帧 | 结果 bag → 世界系 PCD 序列 + TUM 位姿 |
| [lio2glim.py](lio2glim.py) | 将外部 LIO 结果组织为 GLIM 子地图 | 世界系 PCD 序列 + TUM 位姿 → GLIM dump |
| [glim_graph_writer.cpp](glim_graph_writer.cpp) | 生成 GLIM 二进制位姿图的 C++ 源码 | 子图位姿 → `graph.bin`、`values.bin` |
| [glim_graph_writer](glim_graph_writer) | 上述源码的可执行程序，由 `lio2glim.py` 调用 | 同上，通常无需手动运行 |
| [glim2lio.py](glim2lio.py) | 导出 GLIM dump 中的地图和轨迹 | GLIM dump → 世界系 PCD、TUM 位姿及可选全局地图 |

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

TEASER++ 用于 SuperLIO 参考地图重定位，不参与 SOLiD 描述子计算。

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

`poses.txt` 为 TUM 格式：`timestamp tx ty tz qx qy qz qw`。这是 SuperLIO + RPGO 的结果导出工具，输入不是原始传感器 bag，也不是 SOLiD session。其世界系点云适合下述 GLIM 转换，不能替代 `solid2ba.py` 所需的局部点云。

## lio2glim.py：PCD + TUM → GLIM dump

依赖 NumPy、Open3D；生成二进制位姿图还需 g++、GTSAM、gtsam_points 和 Boost.Serialization，以及工作区中的 GLIM 源码。

```bash
python3 tools/lio2glim.py \
  --poses /path/to/lio_export/poses.txt \
  --clouds /path/to/lio_export/clouds \
  --out /path/to/glim_dump \
  --frames-per-submap 10 \
  --voxel-size 0.2
```

输入点云必须已经在世界坐标系下，按文件名排序后与 TUM 位姿逐行对应。脚本将连续帧分组，以每组中间帧作为子图原点，转成子图局部点云，合并、降采样并估计协方差。

| 参数 | 说明 |
| --- | --- |
| `--poses`、`--clouds`、`--out` | 位姿文件、PCD 目录或 glob、输出 dump 目录，均必填 |
| `--frames-per-submap` | 每个子图的帧数，默认 `50` |
| `--voxel-size` | 子图降采样体素边长，默认 `0.5` 米；`0` 关闭 |
| `--knn` | 协方差估计邻居数，默认 `10` |
| `--config` | 指定 GLIM 配置目录；默认自动从工作区查找 |
| `--no-config` | 不复制配置目录 |
| `--no-graph` | 不生成二进制位姿图，仅调试使用，正常加载会失败 |

输出包含编号子图目录、`graph.bin`、`values.bin` 及配置，可交给 GLIM Offline Viewer。此工具只转换数据、构建初始图；地图合并和优化在 Viewer 中执行，转换不会补做原生 GLIM 的子图内 BA。请使用新的输出目录。

## glim_graph_writer.cpp / glim_graph_writer：生成二进制位姿图

`glim_graph_writer.cpp` 是源代码，`glim_graph_writer` 是编译后的可执行程序。`lio2glim.py` 会在程序缺失或相关源码更新后按需编译，并自动调用它。

通常无需手动执行。排查格式问题时可使用：

```bash
tools/glim_graph_writer /path/to/glim_dump /path/to/submap_poses.txt
```

这里的 `submap_poses.txt` **不是带时间戳的 TUM 文件**，而是每个子图一行：

```text
x y z qx qy qz qw
```

程序创建子图位姿、首节点锚定约束和相邻子图约束，写入 `graph.bin`、`values.bin`。它不会执行配准或优化。可执行文件可由 `lio2glim.py` 重新编译，需保留源码及编译依赖。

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

## 两条数据处理路线

```text
SOLiD session 局部点云 + 对齐后的 TUM
  → solid2ba.py → HBA / BALM2 输入 → 用户启动 BA

SuperLIO + RPGO 结果 bag
  → export_superlio.py → 世界系 PCD + TUM
  → lio2glim.py（自动调用 glim_graph_writer）→ GLIM dump
  → GLIM Offline Viewer 合并、优化
  → glim2lio.py → 导出地图和轨迹
```

各 Python 工具均可通过 `python3 tools/<文件名>.py --help` 查看参数。
