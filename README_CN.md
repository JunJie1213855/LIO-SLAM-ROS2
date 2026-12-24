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
| 离线处理 | Python 3.10、开发头文件、pybind11、NumPy、PyYAML、SciPy、Open3D |
| 可视化 | RViz；按需准备 Open3D、Iridescence 或 Rerun；离线 GUI 需要 fonts-noto-cjk |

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

先准备 ROS 2 Humble、含 unstable 的 GTSAM、ROBIN/PMC，以及独立编译的 `livox_ros_driver2`。完整依赖清单、构建选项和常见报错处理见 [环境与构建](docs/quickstart.md#一环境与构建)。GTSAM 头文件与库须来自同一安装。

在 Ubuntu 中安装 Python 绑定构建工具和 GUI 中文字体，再从新的 Bash 终端使用系统 Python 3.10 环境构建。

```bash
# 安装基础依赖
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-dev pybind11-dev \
  python3-pip fonts-noto-cjk

# python 库
python3 -m pip install --user numpy scipy pyyaml open3d
fc-cache -f

# 克隆库
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2

# livox_ros_driver2 环境变量
source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"
```

上面的准备工作做完后，开始编译
```bash
# 开始编译
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash
```


已有仓库直接进入根目录重建。只更新 RPGO 和 Python 扩展时，加载 ROS 与 Livox 环境后执行 `MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select rpgo`。

`RPGO_BUILD_SESSION_RECHECK` 和 `RPGO_BUILD_OFFLINE_PYTHON` 默认均开启，提供离线 CLI 和 pybind11 扩展。构建与运行须使用同一 Python 解释器。从工作区根目录检查绑定并启动 GUI。

```bash
python3 -c 'from tools.core.rpgo_gui_core import load_offline_binding; print(load_offline_binding().capabilities())'
python3 tools/rpgo_offline_gui.py
```

GUI 持有常驻 C++ Session，连续补检复用优化器、描述子与扫描缓存，扩展从 `install/rpgo/lib/rpgo/` 或 `build/rpgo/` 加载。运行需要桌面显示环境，WSL 可使用 WSLg。出现 `Chinese font missing` 时，在运行 GUI 的 Ubuntu 中安装 `fonts-noto-cjk` 后重新启动。Iridescence / Rerun 等可选查看器依赖见 [工具说明](tools/README.md)。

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

# ros1 bag 转换 ros2
rosbags-convert \
  --src /path/to/LiLOC/session-A.bag \
  --dst /path/to/LiLOC/session-A \
  --dst-storage sqlite3 --dst-version 8

# 之后继续转换session B 和 session C
```

路径和原始文件名替换为实际值，`session-A.bag` 仅为示例名称。session-B、session-C 按同样方式转换，每个数据包使用新的输出目录。已有 ROS 2 数据包时可跳过转换。

每个终端先进入工作区根目录。创建对应的 session 目录：
```bash
SESSIONS=$PWD/maps/LiLOC/sessions
mkdir -p $SESSIONS
```

按照不同 session 跑程序。以 `session-A` 为例，首先设置环境变量
```bash
# 设置 session，依次运行  session-A、session-B、session-C
SESSION=session-A
```
启动 LIO 的 Mid-360 配置，两个算法选一个就可以：
* SE(3)-LIO
```bash
# 终端 1 - 前端 LIO
source install/setup.bash
# SE(3)-LIO
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/mid360.yaml" \
  use_sim_time:=true \
  rviz:=false

# 终端 2 - RPGO
source install/setup.bash
SESSIONS=$PWD/maps/LiLOC/sessions
SESSION=session-A
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/outdoor.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/se3_lio_liloc.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/liloc.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/outdoor.yaml" \
  enable_loop_closing:=true \
  coarse_registration_method:=kiss_matcher \
  registration_num_threads:=2 \
  graph_solver:=kimera_pcm \
  use_sim_time:=true \
  rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/se3_lio.rviz" \
  session_dir:="$SESSIONS/$SESSION" \
  save_map_path:="$SESSIONS/optimized_map_${SESSION}.pcd" \
  save_map_on_shutdown:=true
```

* Super-LIO
```bash
# 终端 1 - 前端 LIO
source install/setup.bash
# Super-LIO
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/liloc.yaml" \
  use_sim_time:=true \
  rviz:=false

# 终端 2 - RPGO
source install/setup.bash
SESSIONS=$PWD/maps/LiLOC/sessions
SESSION=session-A
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/outdoor.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/superlio_liloc.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/liloc.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/outdoor.yaml" \
  enable_loop_closing:=true \
  coarse_registration_method:=kiss_matcher \
  registration_num_threads:=2 \
  graph_solver:=kimera_pcm \
  use_sim_time:=true \
  rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/superlio.rviz" \
  session_dir:="$SESSIONS/$SESSION" \
  save_map_path:="$SESSIONS/optimized_map_${SESSION}.pcd" \
  save_map_on_shutdown:=true
```

再在另一终端回放转换后的数据：

```bash
# 终端 3 - 数据集
source install/setup.bash
ros2 bag play /path/to/LiLOC/session-A \
  --clock --rate 1.0 --topics /livox/lidar /livox/imu
```

点云消息类型须为 `livox_ros_driver2/msg/CustomMsg`。若转换后仍保留 ROS 1 的 `livox_ros_driver` 包名，需先适配消息类型再回放，仅重命名话题不够。

需要在线回环与 Session 录制时，在前端启动后、bag 回放前启动 RPGO，命令见 [RPGO 说明](src/RPGO/README.md)。前端与 RPGO 适配器使用一致的 LiLOC 传感器外参，前后端均设置 `use_sim_time:=true`。录制结束时先正常停止 RPGO，确认 `Saved complete session`，再停止前端。

### 2. 对齐已有 Session

录制 session-A、session-B 和 session-C 后，在工作区根目录设置任务目录。输入是 RPGO 输出的 Session（含 `Scans/`），不是 bag 目录。

```bash
RUN_DIR="$PWD/maps/LiLOC"
mkdir -p "$RUN_DIR"
```

**下面两种方式任选一种即可，无需依次执行。** 配置中的首个 Session 为参考；路径相对于任务 YAML，也可使用绝对路径。YAML 不会展开 `$RUN_DIR` 等 shell 变量。输出目录必须尚未存在。

#### 方式一：LT-SLAM 两两逐次合并

LT-SLAM 每次只接受两个 Session。先合并 A+B，再把合并结果 AB 与 C 合并；更多 Session 按同样方式继续加入。

将以下内容保存为 `$RUN_DIR/align.yaml`：

```yaml
method: ltslam
sessions:
  - sessions/session-A
  - sessions/session-B
output_dir: aligned
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

完成后，将以下内容保存为 `$RUN_DIR/align2.yaml`：

```yaml
method: ltslam
sessions:
  - aligned
  - sessions/session-C
output_dir: aligned2
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align2.yaml"
```

#### 方式二：SOLiD / LAMM / Uni-Mapper 多 Session 合并

这三种方法可以在一次任务中输入三个及以上 Session。将以下内容保存为 `$RUN_DIR/align_multi.yaml`，选择一种 `method`；更多 Session 直接追加到列表。

```yaml
method: solid  # 或 lamm、uni_mapper，任选一种
sessions:
  - sessions/session-A
  - sessions/session-B
  - sessions/session-C
output_dir: aligned2
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align_multi.yaml"
```

SOLiD 分别匹配 A↔B、A↔C，要求每个查询与参考 A 有足够重叠；如果 C 主要与 B 重叠，可采用方式一的逐次合并流程。Uni-Mapper 要求输入 Session 位于同一父目录。

两种示例最终都输出 `aligned2`，供下一节使用。不同算法的输入要求与参数见 [SessionAlign](src/Lifelong/SessionAlign/README.md)，参数示例位于 `src/Lifelong/SessionAlign/config/urbannav/`。默认打开 Iridescence，可追加 `visualize:=false` 关闭。

后续地图更新与 BA 分别使用 `update.launch.py` 和 `ba.launch.py`。方式二的结果包含多个查询，运行下一节 Removert 时需在 Removert 任务 YAML 中增加 `query: session-C`（或选择其他查询）；一次只更新参考与所选查询，不会自动处理全部 Session。

### 3. 动态点移除与地图更新

**下面五种方式任选一种即可，不需要依次执行。** 五种方法都使用 `session_align update.launch.py`，通过任务 YAML 的 `method` 选择算法；省略 `method` 时默认使用 Removert。

| method | 输入 | 处理方式 |
| --- | --- | --- |
| `removert` | 已对齐的合并 Session | 比较参考与一个查询会话，检测变化并更新地图 |
| `elitepp` | 按顺序列出的原始 A、B、C | 内部配准、动态点清理、累计地图更新，无需先执行第 2 节的合并 |
| `m_detector` | 单个原始 Session 或已对齐的合并 Session | 按原始时间序列分别双向清理，再累计静态地图；不负责跨会话配准 |
| `hmm_mos` | 单个原始 Session 或已对齐的合并 Session | OpenLMM HMM-MOS 顺序滤波，再汇总静态地图 |
| `erasor` | 单个原始 Session 或已对齐的合并 Session | OpenLMM ERASOR 离线动态去除，再汇总静态地图 |

以下命令从工作区根目录执行，先完成前述构建并设置环境：

```bash
source install/setup.bash
RUN_DIR="$PWD/maps/LiLOC"
mkdir -p "$RUN_DIR"
```

下面的 YAML 均保存在 `$RUN_DIR` 下，文件内路径相对于 YAML 所在目录；也可填写绝对路径。YAML 不展开 `$RUN_DIR` 等 shell 变量。每次运行使用尚未存在的 `output_dir`。

#### 方式一：Removert

将以下内容保存为 `$RUN_DIR/update_removert.yaml`：

```yaml
method: removert
session: aligned2
output_dir: updated_removert
# query: session-C
algorithm_parameters:
  sequence_vfov: 180.0
  keyframe_gap: 3
  downsample_voxel_size: 0.10
  num_omp_cores: 2
```

若 `aligned2` 来自 AB+C，参考侧为 AB、查询侧只有 C，可以省略 `query`；若一次合并 A、B、C，必须取消注释 `query: session-C`（或选择 B），此时只比较 A 与所选查询，不会自动更新全部来源。`sequence_vfov` 按实际雷达视场设置，其余参数覆盖默认 Removert 配置。

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_removert.yaml"
```

#### 方式二：ELitePP

ELitePP 需安装到运行 ROS launch 的同一 Python 环境；未安装时先在工作区根目录执行：

```bash
python3 -m pip install -e src/Lifelong/ELitePP
```

将以下内容保存为 `$RUN_DIR/update_elitepp.yaml`。直接读取原始 A、B、C，不需要 `aligned2`，也不设置 `query`：

```yaml
method: elitepp
sessions:
  - sessions/session-A
  - sessions/session-B
  - sessions/session-C
output_dir: updated_elitepp
algorithm_parameters:
  seed: 0
  registration: {}
  dor:
    stats: {}
    classify: {}
```

列表顺序即处理顺序：A 建立初始地图，B、C 依次配准到累计地图并更新。`{}` 使用算法默认参数；配准和动态点清理参数分别放在 `registration` 与 `dor` 下。

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_elitepp.yaml"
```

#### 方式三：M-detector

前述工作区构建会包含 `m_detector`。将以下内容保存为 `$RUN_DIR/update_m_detector.yaml`：

```yaml
method: m_detector
session: aligned2
output_dir: updated_m_detector
# params_file: /absolute/path/to/load_config_avia.yaml
# algorithm_config: /absolute/path/to/config_multi_mapping.yaml
algorithm_parameters:
  stable_min_points: 30
```

这里使用已对齐的 `aligned2`：入口递归拆回各原始会话，保留公共坐标系位姿，分别执行双向动态清理，再累计结果。仅清理 A 时改成 `session: sessions/session-A`。M-detector 不会自动对齐独立的 A、B、C。

`params_file` 提供检测参数，`algorithm_config` 提供 OpenCV 配置；省略时使用包内默认配置。默认检测视场来自 Avia 模板，需按实际传感器调整，可用 `algorithm_parameters.dyn_obj` 覆盖，具体字段见 [M-detector 配置模板](src/Lifelong/SessionAlign/config/update_m_detector.yaml)。`stable_min_points` 仅控制导出给 BA 的每帧静态观测最少点数，不是动态检测阈值。

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_m_detector.yaml"
```

#### 方式四：HMM-MOS（Uni-Mapper）

使用 OpenLMM 的 HMM-MOS 滤波器，对每个来源按帧顺序处理。需要已构建 `open_lmm`、`open_lmm_ros` 和 `session_align`；工作区默认构建启用 HMM-MOS 与 ERASOR 插件。

将以下内容保存为 `$RUN_DIR/update_hmm_mos.yaml`：

```yaml
method: hmm_mos
session: aligned2
output_dir: updated_hmm_mos
algorithm_parameters:
  dynamic_remover:
    voxel_size: 0.2
    belief_threshold: 0.99
  map_server:
    save_voxel_size: 0.2
  stable_max_distance_m: 0.35
  stable_min_points: 30
```

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_hmm_mos.yaml"
```

#### 方式五：ERASOR（Uni-Mapper）

使用 OpenLMM 的离线 ERASOR 滤波器。将以下内容保存为 `$RUN_DIR/update_erasor.yaml`：

```yaml
method: erasor
session: aligned2
output_dir: updated_erasor
algorithm_parameters:
  dynamic_remover:
    scan_ratio_threshold: 0.20
    min_h: -1.7
    max_h: 3.1
    tf_z: 0.7
    internal_cpu_threads: 1
  map_server:
    save_voxel_size: 0.2
  stable_max_distance_m: 0.35
  stable_min_points: 30
```

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_erasor.yaml"
```

HMM-MOS 和 ERASOR 均不执行跨会话配准：多会话使用已对齐的 `aligned2`，仅清理 A 时可改为 `session: sessions/session-A`。合并输入会递归拆成各原始时间序列，保留公共位姿，逐来源滤波后汇总静态地图。ERASOR 的 `min_h`、`max_h`、`tf_z` 等值需按传感器安装高度和场景调整；示例值只是起点。

新方法的 `dynamic_remover` 参数覆盖相应插件默认值，可选 `algorithm_config` 指定包含 `config.json` 的完整 OpenLMM 配置目录，引用文件须位于目录内。输入格式、单来源执行、禁用额外回环以及 `replace_intensity: false` 由适配器固定管理，避免把仅用于标签显示的动态点混入静态输出。输出仍保留算法自身的体素采样；全量可视化显示的是保存结果的全部有效点。

HMM-MOS／ERASOR 的红色图层表示原始观测中距静态输出超过 `stable_max_distance_m` 的点，包含动态去除、量程过滤和体素采样差异，**不是插件逐点动态标签**。该距离也用于 BA 静态观测筛选，默认 `0.35` 米，需结合体素尺寸调整。

五种方式均生成标准更新 Session、`optimized_map.pcd`、`changes/`、静态观测和结果 `update.yaml`，默认全量预览保存的点云；追加 `visualize:=false` 可关闭预览。ELitePP 的删除图层表示最后一轮融合删除点，M-detector 的删除层包含动态分类及其他被检测器丢弃的点，两者不与 Removert 的 HD/LD 分类逐项等同。

后续 BA 的 `update` 字段应指向**所选输出目录中的结果清单**，例如 `updated_removert/update.yaml`、`updated_elitepp/update.yaml`、`updated_m_detector/update.yaml`、`updated_hmm_mos/update.yaml` 或 `updated_erasor/update.yaml`，不能填写本节的输入任务 YAML。完整参数和 BA 静态观测定义见 [更新方法选择](src/Lifelong/SessionAlign/README.md#选择地图更新方法)。

### 4.雷达地图 BA 调整
仓库集成 HBA 和 BALM2 算法，用来优化地图中的位姿和点云，使用方法如下，创建对应的配置文件

```bash
SESSIONS="$PWD/maps/LiLOC/sessions"
RUN_DIR="$PWD/maps/LiLOC"
touch $RUN_DIR/ba.yaml
```

文件 `ba.yaml` 的内容如下（这里以 Removert 输出为例；选择其他更新方法时，替换 `update` 路径）：
```yaml
# balm2 或者 hba 都可以
method: balm2
update: updated_removert/update.yaml
output_dir: ba_balm2
min_points: 1000
stride: 1
voxel: 2.0
visualization: live
```

执行 BA 优化
```bash
ros2 launch session_align ba.launch.py config:="$RUN_DIR/ba.yaml"
```

### 5. 参考地图重定位与离线工具

- **重定位**：准备参考 PCD 和同坐标系 Session，按 [重定位指南](docs/5.relocation.md) 配置 SuperLIO。
- **离线回环补检**：运行下面的命令，选择已有 Session 与补检区域，点击补检即可

```bash
python3 tools/rpgo_offline_gui.py
```

- **查看地图**：运行下米纳啊的命令；默认 Open3D 全量加载，按强度着色，不默认降采样。
```bash
`python3 tools/view_global_map.py /path/to/optimized_map.pcd` 
```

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
