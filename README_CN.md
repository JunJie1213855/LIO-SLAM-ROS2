# LIO-SLAM-ROS2：激光惯性定位与长期建图（ROS 2）

[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)

[English](README.md) | 简体中文 | [完整运行指南](docs/quickstart.md) | [功能包与参数索引](docs/quickstart.md#功能包执行与参数索引)

LIO-SLAM-ROS2 是面向 **Ubuntu 22.04 / ROS 2 Humble** 的 LiDAR–IMU 工作区，将实时里程计、在线回环、参考地图重定位、多会话地图对齐、长期地图更新和离线几何优化组织到同一条工作流中。前端、描述子与离线对齐算法可独立选择，各阶段通过标准 Session 交换数据。

---

## 视频演示

### SE3LIO 自适应体素化 · 4:43

https://github.com/user-attachments/assets/91fbcbc5-4fd2-4413-8c6c-0e71af5a9443

### UrbanNav 回环检测 · 6:23

https://github.com/user-attachments/assets/38b2e71c-f5e3-4bcf-946d-02c7d282386f

### NCLT 离线 RPGO · 1:45

https://github.com/user-attachments/assets/c1d279e6-79c3-4e17-95dc-77076ff15b9d

### LiLOC 地图合并 · 3:28

https://github.com/user-attachments/assets/7e253631-c96e-486e-a165-000c68ca8863

### NCLT 重定位 · 4:07

https://github.com/user-attachments/assets/2cce048e-b062-4e96-b5cc-91e304483bb7

### UrbanNav 重定位 · 1:51

https://github.com/user-attachments/assets/e204918c-0d59-4d86-831b-975476042a10

---

## 项目作用

从一次采集到长期使用，建图系统需要持续解决“当前位置在哪里、轨迹能否闭合、多次采集如何对齐、环境变化后地图如何更新”。本工作区对应组织了四个阶段：

1. **在线建图与录制**：SuperLIO 或 SE(3)-LIO 融合 LiDAR 与 IMU；RPGO 检测回环、优化位姿图并保存 Session。
2. **多会话对齐**：用 SOLiD、LT-SLAM、LAMM 或 Uni-Mapper 将不同批次采集变换到共同坐标系。
3. **长期地图更新**：Removert 比较跨会话观测，检测变化并筛选稳定扫描。
4. **地图几何优化**：HBA 或 BALM2 优化稳定观测对应的位姿并重建地图。

![LIO-SLAM-ROS2 分层系统架构：运行底座、数据接入、算法处理、Session 与应用能力](docs/workflow.svg)

参考地图重定位可独立使用：SuperLIO 先局部跟踪，再通过 SOLiD 候选检索、KISS-Matcher 粗配准和 GICP 精配准接入参考地图。

## 主要功能

- **可选前端**：SuperLIO、SE(3)-LIO，以及可选的纯 LiDAR 前端 KISS-ICP。
- **在线回环与图优化**：SC / SOLiD 候选检索，KISS-Matcher 与 small_gicp 配准，PCM3D 或 Huber 鲁棒处理及 iSAM2 增量求解。
- **统一数据录制**：关键帧局部扫描、SC / SOLiD 两套描述子、时间戳、位姿和 g2o，便于复用同一批数据比较算法。
- **多会话合并**：统一 `session_align` 启动入口，支持四种对齐方法和标准化输出。
- **长期地图维护**：Removert 变化检测、LAMM 动态点清理，以及 HBA / BALM2 离线优化。
- **参考地图重定位**：结合参考 PCD 与同坐标系 Session，支持大地图候选检索与配准验收。
- **交互工具**：离线 RPGO 补检 GUI、NCLT 原始数据发布和 Open3D / Iridescence / Rerun / RViz 地图查看。
- **数据集配置与示例**：Unitree L1、UrbanNav、NCLT 与 Livox Avia；话题、逐点时间和外参按实际数据配置。

## 环境与依赖

| 项目 | 要求与用途 |
| --- | --- |
| 操作系统 / ROS | Ubuntu 22.04、ROS 2 Humble |
| 构建 | C++ 工具链、CMake、colcon；默认 Release、symlink-install |
| 数学与点云 | Eigen、PCL、OpenCV、yaml-cpp、OpenMP |
| 图优化 / BA | GTSAM（含 unstable）、Ceres（BALM2） |
| 配准 | 仓库内的 KISS-Matcher、small_gicp；KISS-Matcher 还依赖 TBB、ROBIN、FLANN、LZ4 |
| 日志 | glog、gflags |
| 传感器 | 已构建并加载的 Livox ROS 2 驱动环境 |
| 离线处理 | Python 3、NumPy、PyYAML、SciPy；部分点云处理与显示需要 Open3D |
| 可视化 | RViz；按需准备 Open3D、Iridescence 或 Rerun |

先安装 ROS 2 和所需原生依赖，再构建工作区。第三方库布局见 [thirdparty](thirdparty/README.md)，构建配置见 [colcon_defaults.yaml](colcon_defaults.yaml)。所有使用 GTSAM 的包须保持相同的头文件与库 ABI；默认配置指向 `/usr/local/lib/cmake/GTSAM` 与 `/usr/local/lib/cmake/GTSAM_UNSTABLE`。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `src/Location/` | SuperLIO、SE3LIO、KISS-ICP 前端 |
| `src/Descriptor/` | SC 与 SOLiD 描述子和独立入口 |
| `src/RPGO/` | 在线回环、图优化、Session 录制与离线补检 |
| `src/Lifelong/SessionAlign/` | 对齐、地图更新、BA 的统一任务入口 |
| `src/Lifelong/LT-Mapper/` | LT-SLAM 对齐与 Removert 地图更新 |
| `src/Lifelong/LAMM/` | 多会话合并与动态点清理 |
| `src/Lifelong/uni-mapper/` | OpenLMM / Uni-Mapper 集成 |
| `src/BA/` | HBA 与 BALM2 |
| `thirdparty/` | 工作区共用配准依赖 |
| `tools/` | NCLT 发布器、离线 RPGO GUI、地图查看器 |
| `tests/` | 工作区脚本与数据交接回归测试 |
| `docs/` | 运行指南、实现说明和完整演示视频 |

## 编译与检查

在未加载旧工作区的新终端执行。将 Livox 安装路径替换为本机路径：

```bash
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2

source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"

MAKEFLAGS=-j2 colcon build --executor sequential
source install/setup.bash
```

默认跳过 `solid_ros`、`scancontext_ros2` 和 `kiss_icp` 三个可选包；RPGO 内置的 SC / SOLiD 和 `solid_multi_session` 仍参与默认构建。按需启用可选包：

```bash
colcon build --executor sequential \
  --packages-select solid_ros scancontext_ros2 kiss_icp --packages-skip
source install/setup.bash
```

依赖齐备后，可运行工作区回归测试；这些测试使用临时小数据，不启动整段建图或可视化窗口：

```bash
source /opt/ros/humble/setup.bash
python3 -m unittest discover -s tests -v
```

部分测试依赖已编译的 RPGO 离线工具、PCL 或 Open3D，详细要求见 [测试说明](tests/README.md)。

## 快速启动

### 1. 下载与回放 LiLOC 数据集

从 [LiLOC Google Drive](https://drive.google.com/drive/folders/14u6axUkISU5j9CxxUYEoU7Le1qneiOvA?usp=sharing) 下载原始 ROS 1 School 数据集，使用 [rosbags](https://ternaris.gitlab.io/rosbags/topics/convert.html) 将 `.bag` 转换为 ROS 2 格式：

```bash
python3 -m pip install --user rosbags

rosbags-convert \
  --src /path/to/LiLOC/session-A.bag \
  --dst /path/to/LiLOC/session-A \
  --dst-storage sqlite3 --dst-version 8
```

路径和原始文件名替换为实际值，`session-A.bag` 仅为示例名称。session-B、session-C 按同样方式转换，每个数据包使用新的输出目录。已有 ROS 2 数据包时可跳过转换。

每个终端先进入工作区根目录。启动 SE(3)-LIO 的 Mid-360 配置，再在另一终端回放转换后的数据：

```bash
# 终端 1
source install/setup.bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/mid360.yaml" \
  use_sim_time:=true rviz:=true

# 终端 2
source install/setup.bash
ros2 bag play /path/to/LiLOC/session-A \
  --clock --rate 0.5 --topics /livox/lidar /livox/imu
```

点云消息类型须为 `livox_ros_driver2/msg/CustomMsg`。若转换后仍保留 ROS 1 的 `livox_ros_driver` 包名，需先适配消息类型再回放，仅重命名话题不够。

需要在线回环与 Session 录制时，在前端启动后、bag 回放前启动 RPGO，命令见 [RPGO 说明](src/RPGO/README.md)。前端与 RPGO 适配器使用一致的 LiLOC 传感器外参，前后端均设置 `use_sim_time:=true`。录制结束时先正常停止 RPGO，确认 `Saved complete session`，再停止前端。

### 2. 对齐已有 Session

录制 session-A 和 session-B 后，将 `SESSIONS_DIR` 指向 RPGO 输出的 Session 父目录（会话内含 `Scans/`），不是转换后的 bag 目录：

```bash
SESSIONS_DIR="/path/to/LiLOC/sessions"
RUN_DIR="$(mktemp -d)"
cat > "$RUN_DIR/align.yaml" <<EOF
method: ltslam
sessions:
  - "$SESSIONS_DIR/session-A"
  - "$SESSIONS_DIR/session-B"
output_dir: "$RUN_DIR/aligned"
EOF
ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

`method` 可选 `solid`、`ltslam`、`lamm`、`uni_mapper`，首个 Session 为参考。不同算法的输入限制与参数见 [SessionAlign](src/Lifelong/SessionAlign/README.md)。对齐结果默认通过 Iridescence 查看，可追加 `visualize:=false` 关闭。后续地图更新与 BA 分别使用 `update.launch.py` 和 `ba.launch.py`，任务 YAML 示例见 [完整运行指南](docs/quickstart.md)。

### 3. 参考地图重定位与离线工具

- **重定位**：准备参考 PCD 和同坐标系 Session，按 [重定位指南](docs/5.relocation.md) 配置 SuperLIO。
- **离线回环补检**：运行 `python3 tools/rpgo_offline_gui.py`，选择已有 Session 与补检区域。
- **查看地图**：运行 `python3 tools/view_global_map.py /path/to/optimized_map.pcd`；默认 Open3D 全量加载，按强度着色，不默认降采样。
- **NCLT 数据发布**：输入格式和参数见 [工具说明](tools/README.md)。

## 算法与数据交接

SC / SOLiD 负责候选地点检索，配准负责估计并验证几何变换，RPGO 将验收后的约束加入位姿图。在线回环修正地图侧位姿与 TF，前端继续提供连续局部跟踪。离线对齐、变化检测和 BA 使用相同的 Session 约定：

```text
Session/
├── Scans/                 # 传感器局部坐标系关键帧
├── SCs/                   # Scan Context 描述子
├── SOLiDs/                # SOLiD 描述子
├── times.txt
├── posegraph.g2o
├── optimized_poses.txt
├── optimized_map.pcd
└── session.yaml           # 来源、帧范围与处理信息
```

合并后的 Session 可继续作为下一轮对齐输入。Removert 更新依赖清单记录的源会话，运行前需保留原始路径；更新结果的 `update.yaml` 供 BA 使用。旧 `SCDs/` 和旧图文件名作为兼容输入读取，具体格式见 [SessionAlign 数据交接](src/Lifelong/SessionAlign/README.md#阶段交接)。

## 实现文档

| 主题 | 文档 |
| --- | --- |
| 构建、数据集与完整流程 | [Quickstart](docs/quickstart.md) |
| 前端、回环与录制 | [LIO / RPGO](docs/1.lio_loop_rpgo.md) |
| 多会话对齐 | [地图合并](docs/2.map_merge.md) |
| 长期更新与变化检测 | [Removert](docs/3.lifelong_removert.md) |
| 地图几何优化 | [HBA / BALM2](docs/4.lidar_mapba.md) |
| 参考地图重定位 | [运行说明](docs/5.relocation.md) · [数学说明](docs/relocation_math.md) |
| 地图与状态显示 | [可视化指南](docs/6.visualization.md) |
| 各包入口与参数 | [功能包索引](docs/quickstart.md#功能包执行与参数索引) |

## 使用范围

演示录屏覆盖自适应体素化、在线回环、离线 RPGO、地图合并和参考地图重定位，不代表统一条件下的精度或实时性基准。更换传感器或数据集时，需核对消息类型、时间单位、外参与坐标系；不同终端共用回放时钟，同一棵 TF 树只启用一个在线回环后端。运行新的对齐、更新或 BA 任务时使用新的输出目录。

## 许可证与致谢

仓库集成多个上游项目，各组件保留各自许可证，详见对应目录中的 `LICENSE`；RPGO 移植代码来源见 [许可记录](src/RPGO/licenses/README.md)。

感谢 SuperLIO、SE(3)-LIO、KISS-ICP、Scan Context、SOLiD、Kimera-RPGO、KISS-Matcher、small_gicp、LT-Mapper / Removert、LAMM、OpenLMM / Uni-Mapper、HBA、BALM、GTSAM 及可视化工具的开源工作。
