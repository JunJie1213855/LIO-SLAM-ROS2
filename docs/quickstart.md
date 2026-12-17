# Quickstart

第一次使用先按[一、环境与构建](#一环境与构建)准备工作区。要录制、合并并更新地图，从[二、Unitree 四阶段流程](#二unitree-四阶段流程)开始。只想看在线回环并保存 PCD，可直接用[三、UrbanNav 在线回环与地图保存](#三urbannav-在线回环与地图保存)。

从仓库内启动 Bash，将数据集变量赋值为实际目录。每个终端各自加载工作区和所需变量。同一棵 TF 树只启动一个在线回环后端。

## 功能包执行与参数索引

本页给出阶段串联和数据集示例；执行入口、参数默认值、单位、输入格式及配置优先级
以对应功能包 README 为准。`名称:=值` 是 Launch 参数；算法 YAML/JSON 的键在配置文件中修改。

| 功能包 | 执行与参数说明 |
| --- | --- |
| `super_lio_slam` | [前端及参考地图重定位](../src/Location/SuperLIO/README.md#parameters) |
| `se3_lio` | [SE(3)-LIO、运行时读取器及 t/R 外参](../src/Location/SE3LIO/README.md#parameters) |
| `kiss_icp` | [纯 LiDAR 里程计与 TF](../src/Location/KISS-ICP/ros/README.md#parameters) |
| `rpgo` | [配置覆盖、回环、配准、图优化与 Session/地图保存](../src/RPGO/README.md#parameters) |
| `scancontext_ros2` | [独立描述子提取与显示](../src/Descriptor/SC/README.md#parameters) |
| `solid_ros`、`solid_multi_session` | [独立录制、跨会话检索与对齐](../src/Descriptor/SOLID/README.md#parameters) |
| `session_align` | [三阶段任务 YAML 与清单交接](../src/Lifelong/SessionAlign/README.md#parameters) |
| `ltslam` | [SC/ICP 双会话对齐](../src/Lifelong/LT-Mapper/ltslam/README.md#parameters) |
| `removert` | [变化检测、视场、筛帧与稳定观测导出](../src/Lifelong/LT-Mapper/ltremovert/README.md#parameters) |
| `hba` | [分层优化、采样尺度与辅助入口](../src/BA/HBA/README.md#parameters) |
| `balm2` | [真实数据 BA 与算法实验入口](../src/BA/BALM/README.md#parameters) |
| `btc_loop` | [LAMM 多会话合并与结果导出](../src/Lifelong/LAMM/btc_test-master/README.md#parameters) |
| `m_detector` | [LAMM 动态点双向清理](../src/Lifelong/LAMM/M-detector/README.md#parameters) |
| `elite` | [首会话、后续会话及长期地图更新](../src/Lifelong/ELitePP/README.md#parameters) |
| `open_lmm`、`open_lmm_ros` | [JSON 算法配置](../src/Lifelong/uni-mapper/README.md#多会话合并配置与参数说明) · [ROS 启动与 action 参数](../src/Lifelong/uni-mapper/ros/README.md#parameters) |

大地图默认全量 Open3D 显示，命令见 [可视化指南](6.visualization.md)。

## 一、环境与构建

### 1. 安装系统与 Python 依赖

以下步骤面向 Ubuntu 22.04 / ROS 2 Humble。先安装 ROS 2 Humble，在未加载旧工作区的新 Bash 终端执行。WSL 用户在运行本项目的 Ubuntu 发行版中安装这些依赖。

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git python3-colcon-common-extensions \
  python3-dev pybind11-dev python3-pip \
  libeigen3-dev libpcl-dev libopencv-dev libyaml-cpp-dev \
  libgoogle-glog-dev libgflags-dev libceres-dev libboost-all-dev \
  libtbb-dev libomp-dev libflann-dev liblz4-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
  ros-humble-rviz2 fonts-noto-cjk
/usr/bin/python3 -m pip install --user numpy scipy pyyaml open3d
fc-cache -f
```

离线 RPGO GUI 默认构建 pybind11 扩展，需要 `python3-dev` 和 `pybind11-dev`。
`fonts-noto-cjk` 用于 GUI 中文字体，缺少时 `configure_font()` 会在启动阶段报错。
Iridescence 对齐/地图更新窗口额外需要 `/usr/bin/python3 -m pip install --user pyridescence`，
Rerun 查看器额外需要 `/usr/bin/python3 -m pip install --user rerun-sdk`。

以下原生依赖需要提前准备好，然后再编译工作区。

| 依赖 | 编译前检查 |
| --- | --- |
| GTSAM 与 GTSAM unstable | 默认安装前缀为 `/usr/local`，应存在 `/usr/local/lib/cmake/GTSAM/GTSAMConfig.cmake` 与 `/usr/local/lib/cmake/GTSAM_UNSTABLE/GTSAM_UNSTABLEConfig.cmake` |
| ROBIN 及 PMC | 安装 KISS-Matcher 所需的 ROBIN 及其 PMC 依赖，使 CMake 能找到 `robinConfig.cmake`，例如 `/usr/local/lib/cmake/robin/robinConfig.cmake` |
| Livox ROS 2 驱动 | 在独立工作区编译 `livox_ros_driver2`，将下面的 `LIVOX_INSTALL` 指向其安装目录 |

KISS-Matcher 与 small_gicp 源码随仓库提供，KISS-Matcher 会使用已安装的 ROBIN、TBB、FLANN 和 LZ4。
当前构建依赖见 [第三方依赖](../thirdparty/README.md)。
所有 GTSAM 消费者应使用同一套头文件和库。安装位置不同时，先调整 `colcon_defaults.yaml` 中的 GTSAM 与 RPATH 路径。
默认构建依赖 `colcon-defaults` 和 `colcon-metadata`，二者包含在 `python3-colcon-common-extensions` 中。

### 2. 编译整个工作区

首次获取源码时执行克隆，已有仓库则直接进入根目录。构建与运行使用 Ubuntu 系统 Python 3.10，在退出 Conda 等环境的终端中操作。

```bash
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2
export WS_DIR="$PWD"

source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"

MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source "$WS_DIR/install/setup.bash"
```

本机已有仓库可用 `cd /home/ros/rosws/LIO-SLAM-ROS2`，Livox 安装路径按实际位置设置。
`--executor sequential` 控制功能包逐个构建，两个并行变量限制包内部的编译并发，内存充足时可提高。
`colcon_defaults.yaml` 统一包发现、Release、symlink-install 和 GTSAM/RPATH，
`colcon.meta` 为 RPGO 开启 KISS-Matcher。用 `colcon list` 检查包发现结果。

默认跳过 `solid_ros`（独立 SOLiD 录制）、`scancontext_ros2`（独立 SC 提取）和 `kiss_icp`（纯 LiDAR 里程计）。
RPGO 内置的 SC / SOLiD 及 `solid_multi_session` 仍参与默认构建。需要独立可选包时执行以下命令，末尾空的 `--packages-skip` 清空默认跳过列表。

```bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --packages-select solid_ros scancontext_ros2 kiss_icp --packages-skip
source install/setup.bash
```

### 3. 已有工作区增量更新

已有依赖和构建产物时，在新终端加载 ROS 与 Livox 环境，从工作区根目录重建。
只更新离线 RPGO 及 Python 绑定可以执行以下命令。

```bash
source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select rpgo
source install/setup.bash
```

更新多个模块时使用整个工作区的构建命令。首次只编译 SuperLIO 时用 `--packages-up-to super_lio_slam`，同时构建其 RPGO 依赖。

离线 CLI 与绑定的 CMake 选项分别为 `RPGO_BUILD_SESSION_RECHECK` 和 `RPGO_BUILD_OFFLINE_PYTHON`，默认均为 `ON`。
若之前在缓存中关闭过它们，重新配置时将它们设置为 `ON`。
仅需 CLI 时可关闭 `RPGO_BUILD_OFFLINE_PYTHON`，此时 GUI 可通过 `--binary` 指定 CLI 运行。
如果旧缓存仍引用迁移前的 `src/Location/RPGO`，重建该包时加 `--cmake-clean-cache`。

### 4. 检查绑定与启动离线 GUI

从工作区根目录执行。绑定与运行解释器须匹配，构建目录缓存中的 `Python3_EXECUTABLE` 可用于确认编译时的解释器路径。

```bash
/usr/bin/python3 -c 'from tools.core.rpgo_gui_core import load_offline_binding; print(load_offline_binding().capabilities())'
/usr/bin/python3 tools/rpgo_offline_gui.py
```

第一条命令应输出包含 `kiss_matcher`、`query_ids`、`cpu_threads` 等字段的 JSON。
GUI 自动在 `install/rpgo/lib/rpgo/` 和 `build/rpgo/` 查找 `_rpgo_offline*.so`。
加载 Session 后创建持久 C++ 对象，连续补检复用图优化器、描述子和扫描缓存。
校正预览默认复用最多 100 万个采样点，完整 PCD 导出由界面选项控制。
使用 GUI 需要可用的桌面显示，WSL 可使用 WSLg。

| 报错 | 处理方法 |
| --- | --- |
| `Chinese font missing` | 在运行 GUI 的 Ubuntu 中安装 `fonts-noto-cjk`，执行 `fc-cache -f` 后重新启动 |
| 找不到 pybind11 或 Python 开发组件 | 安装 `pybind11-dev python3-dev`，重新构建 `rpgo` |
| 找不到 `_rpgo_offline` | 确认已重建安装 `rpgo`，两个离线构建选项均开启，运行与构建使用相同的 Python 解释器 |
| 找不到 GTSAM / ROBIN / Livox | 检查上面的原生依赖、安装前缀和 Livox 环境，依赖准备完成后重建 |

### 5. 运行检查

```bash
source install/setup.bash
OMP_NUM_THREADS=4 /usr/bin/python3 -m unittest \
  tests.test_session_recheck tests.test_rpgo_gui_core tests.test_rpgo_gui_log
OMP_NUM_THREADS=4 ctest --test-dir build/rpgo --output-on-failure
```

工作区完整回归测试可运行 `/usr/bin/python3 -m unittest discover -s tests -v`。
部分测试需要已编译的离线工具、PCL 或 Open3D，详见 [测试说明](../tests/README.md)。

每个运行终端先加载本工作区。

```bash
# 启动环境
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source install/setup.bash

# 创建输出目录
export OUT="$PWD/maps"
mkdir -p "$OUT"
```

`OUT` 是总输出目录，`RUN` 是本次任务目录。每次重新录制、对齐或 BA 时使用新的输出目录。内存分配器默认使用系统实现。需要 jemalloc 时安装 `libjemalloc-dev`，在 `colcon_defaults.yaml` 的 `build.cmake-args` 中加入 `-DWITH_JEMALLOC=ON` 后重建。

## 二、Unitree 四阶段流程

示例的录制数据位于 `$UNITREE_DATA/session-1` 和 `$UNITREE_DATA/session-2`。只在录制时播放 bag。已有完整 Session 可以直接跳到[对齐已有 Session](#对齐已有-session)。

### 选择 Unitree 前端

参数含义分别见 [SuperLIO](../src/Location/SuperLIO/README.md#parameters) 和
[SE(3)-LIO](../src/Location/SE3LIO/README.md#parameters)。

在终端 1 任选一种启动方式。在终端 2 启动 RPGO 时，将 `FRONTEND` 设为对应的 `superlio` 或 `se3_lio`。

**Super-LIO**

```bash
SENSOR_CONFIG="$WS_DIR/src/Location/SuperLIO/config/common/unitree_l1.yaml"
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$SENSOR_CONFIG" \
  use_sim_time:=true rviz:=false
```

**SE(3)-LIO**

```bash
ros2 launch se3_lio run.launch.py \
  config:="$WS_DIR/src/Location/SE3LIO/ros/ros2/config/unitree_l1.yaml" \
  use_sim_time:=true rviz:=false
```

SE(3)-LIO 的 Unitree 配置使用运行时参数 `lidar_type: velodyne`。Unitree 点云自带以秒为单位的 `float32 time`，这条输入路径直接读取逐点时间。

### 录制两段 Session

本节 `backend_config`、`descriptor_config`、`adapter_config`、`registration_config` 的加载顺序、
`descriptor` 与 `session_dir` 的含义见 [RPGO 参数表](../src/RPGO/README.md#parameters)。

终端 2 在第一次录制前设置任务目录。后续同一任务复用这个 `RUN`。切换终端时把打印的绝对路径重新赋给 `RUN`。

```bash
export RUN="$OUT/unitree_$(date +%Y%m%d_%H%M%S)"
export SESSIONS="$RUN/sessions"
mkdir -p "$SESSIONS"
echo "$RUN"
```

终端 2 首次使用 `SESSION=session-1`。第二次改为 `SESSION=session-2`，再执行同一条启动命令：

```bash
FRONTEND=superlio  # 选 SE(3)-LIO 时改为 se3_lio
SESSION=session-1
case "$FRONTEND" in
  superlio) ADAPTER_CONFIG="$WS_DIR/src/RPGO/config/adapter/superlio_unitree.yaml" ;;
  se3_lio) ADAPTER_CONFIG="$WS_DIR/src/RPGO/config/adapter/indoor.yaml" ;;
esac
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$WS_DIR/src/RPGO/config/backend/indoor.yaml" \
  registration_config:="$WS_DIR/src/RPGO/config/registration/indoor.yaml" \
  adapter_config:="$ADAPTER_CONFIG" \
  descriptor_config:="$WS_DIR/src/RPGO/config/descriptor/indoor.yaml" \
  session_dir:="$SESSIONS/$SESSION" \
  use_sim_time:=true rviz:=true \
  rviz_config:="$WS_DIR/src/RPGO/ros2/rviz/$FRONTEND.rviz"
```

Unitree 本例按室内场景加载四类 `indoor.yaml` 配置（Super-LIO 使用其专用 adapter）；默认选择 SOLiD，改用 SC 时只加 `descriptor:=sc`，仍保留室内的两套门槛。SC 距离上限 `0.10`、SOLiD 相似度下限 `0.99`，源子图和当前帧的配准覆盖率均须 `>90%`。只录制而不启用单会话闭环时，加 `enable_loop_closing:=false`。两种录制方式都会保存 SC 和 SOLiD 描述子。更换传感器时，将 adapter 的 `body_from_sensor` 和描述子文件中的视场、范围与实际数据对齐。具体参数、覆盖顺序和离线分箱限制见 [RPGO 描述子配置](../src/RPGO/README.md#描述子独立配置)。

终端 3 等 `Loop backend ready` 后播放对应的数据。第二次也把这里的 `SESSION` 改为 `session-2`。

```bash
SESSION=session-1
UNITREE_DATA="/path/to/unitree_dataset"
ros2 bag play "$UNITREE_DATA/$SESSION" \
  --clock --rate 0.5 --topics /unilidar/cloud /unilidar/imu
```

每段播放结束后等待后端处理完成，在终端 2 正常按 Ctrl+C。确认出现 `Saved complete session` 后，再停止终端 1 的前端。下一段重新启动所选前端和 RPGO。每个完整 Session 下有 `Scans/`、`SCs/`、`SOLiDs/`、`times.txt`、`posegraph.g2o` 和 `optimized_map.pcd`。

若对齐时报缺少 `singlesession_posegraph.g2o`，先核对输入路径和录制终端的保存日志。录制未完成时，重新录制缺失的那一段。

### 对齐已有 Session

任务字段见 [SessionAlign](../src/Lifelong/SessionAlign/README.md#parameters)；
算法参数按 `method` 查阅 [LT-SLAM](../src/Lifelong/LT-Mapper/ltslam/README.md#parameters)
或 [SOLiD](../src/Descriptor/SOLID/README.md#parameters)。

三个离线阶段统一用已有的 `session_align` 包启动。每阶段传入一个 YAML，文件中的相对路径以该 YAML 所在目录为基准。对齐完成后默认打开 Iridescence，追加 `visualize:=false` 可关闭。地图更新完成后同样打开 Iridescence，BA 使用 RViz，追加 `rviz:=false` 可关闭。每次计算使用新的输出目录。

如果刚录完，留在终端 2，直接沿用上一步的 `RUN` 和 `SESSIONS`，跳过下面这个代码块。只有复用以前的录制时才重新设置路径。把 `SESSIONS` 指向实际包含 `session-1/Scans` 和 `session-2/Scans` 的目录。

```bash
# 仅在复用已有 Session 时执行。先替换占位路径。
export SESSIONS="/path/to/recorded/sessions"
export RUN="$OUT/unitree_reuse_$(date +%Y%m%d_%H%M%S)"
```

使用统一入口创建并执行对齐任务。

```bash
mkdir -p "$RUN"
cat > "$RUN/align.yaml" <<EOF_ALIGN
method: ltslam
sessions:
  - "$SESSIONS/session-1"
  - "$SESSIONS/session-2"
output_dir: "$RUN/aligned"
EOF_ALIGN

ros2 launch session_align align.launch.py config:="$RUN/align.yaml"
```

`method` 可选 `solid`、`ltslam`、`lamm` 或 `uni_mapper`。LAMM 直接读取 Session，Uni-Mapper 自动启动合并。对比两种算法时用相同输入和不同的 `output_dir`。第一项是参考会话。LT-SLAM 接受一对会话，目录可以分开存放，SOLiD 可对齐多个与参考会话有重叠的查询会话。可选 `algorithm_config` 指向所选算法自己的参数 YAML。

输出 `aligned/` 是标准 Session，含 `optimized_map.pcd`、`optimized_poses.txt` 和 `session.yaml`。Iridescence 打开结果地图，按源会话分色显示轨迹。

### 用 Removert 更新地图，再运行 BA

视场、`keyframe_gap`、帧范围及静态判定参数见
[Removert 参数表](../src/Lifelong/LT-Mapper/ltremovert/README.md#parameters)；
BA 任务字段见 [SessionAlign](../src/Lifelong/SessionAlign/README.md#parameters)，
求解器入口分别见 [HBA](../src/BA/HBA/README.md#parameters) 和 [BALM2](../src/BA/BALM/README.md#parameters)。

以下命令接上一步。若对齐时改了 `output_dir`，同步替换合并 Session 路径。
Unitree L1 的示例把算法参数写在同一个任务文件，其他参数见 [update.yaml](../src/Lifelong/SessionAlign/config/update.yaml)。

```bash
cat > "$RUN/update.yaml" <<'YAML'
session: aligned
output_dir: updated
algorithm_parameters:
  sequence_vfov: 180.0
  keyframe_gap: 3
  num_omp_cores: 4
YAML

ros2 launch session_align update.launch.py config:="$RUN/update.yaml"
```

`update.yaml` 是本次任务的输入配置，`updated/update.yaml` 是成功后供 BA 使用的结果清单。多个查询会话时，在输入配置中加 `query: 会话名`。Iridescence 中可以单独开关更新地图、HD、LD 和 Strong/Weak PD/ND 图层。

示例用 `keyframe_gap: 3` 降低投影内存。遇到 `SIGKILL: 9` 时，可用 `journalctl -k -n 100 --no-pager` 查看是否发生 OOM。增大采样间隔会降低扫描密度。

更新成功后，选择 BA 方法并启动。下面的筛帧参数适用于本例 Unitree 稳定扫描，其他数据集请按每帧点数调整。

```bash
cat > "$RUN/ba.yaml" <<'YAML'
method: balm2
update: updated/update.yaml
output_dir: ba_balm2
min_points: 1000
stride: 1
voxel: 2.0
visualization: live
YAML

ros2 launch session_align ba.launch.py config:="$RUN/ba.yaml"
```

`visualization: live` 显示 BALM2 迭代位姿和抽样稳定点云，最终地图重建后切换为优化前后对比。用 `after` 只显示完成结果。选择 HBA 时设置 `method: hba`、`visualization: after` 和新的 `output_dir`。HBA 默认两层，至少需要 51 个参与优化的稳定帧。BA 输出包括 `final_map.pcd`、`poses/` 和 `ba.yaml`。

## 三、UrbanNav 在线回环与地图保存

从仓库根目录启动，每个终端都加载本工作区。选择一个前端，由 RPGO 的 launch 打开对应的 RViz。第三个终端播放 UrbanNav bag。

### 选择 UrbanNav 前端

`config` 与 `sensor_config` 属于不同前端，参数分别见
[SE(3)-LIO](../src/Location/SE3LIO/README.md#parameters) 和 [SuperLIO](../src/Location/SuperLIO/README.md#parameters)。

在终端 1 任选一种启动方式。SE(3)-LIO 的 UrbanNav 配置使用运行时参数 `lidar_type: velodyne`，两份配置使用相同的 UrbanNav 雷达外参。

**Super-LIO**

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$WS_DIR/src/Location/SuperLIO/config/common/urbannav.yaml" \
  use_sim_time:=true rviz:=false
```

**SE(3)-LIO**

```bash
ros2 launch se3_lio run.launch.py \
  config:="$WS_DIR/src/Location/SE3LIO/ros/ros2/config/urbannav.yaml" \
  use_sim_time:=true rviz:=false
```

本例 UrbanNav 点云没有逐点时间字段。Super-LIO 使用扫描时间，SE(3)-LIO 根据方位角估计逐点时间。

### 启动 RPGO 并录制 Session

配准算法、设备、误差验收门槛和保存设置见 [RPGO README](../src/RPGO/README.md#parameters)。

在终端 2 将 `FRONTEND` 设为终端 1 所选的前端，第一次录制时设置任务目录。两条路线均使用 SOLiD 和室外 CPU VGICP。

```bash
FRONTEND=se3_lio  # 选 Super-LIO 时改为 superlio
RUN="$OUT/urbannav_${FRONTEND}_$(date +%Y%m%d_%H%M%S)"
SESSIONS="$RUN/sessions"
mkdir -p "$SESSIONS"

case "$FRONTEND" in
  superlio) ADAPTER_CONFIG="$WS_DIR/src/RPGO/config/adapter/superlio_urbannav.yaml" ;;
  se3_lio) ADAPTER_CONFIG="$WS_DIR/src/RPGO/config/adapter/outdoor.yaml" ;;
esac
```

录制同一任务的多段数据时，复用 `RUN` 和 `SESSIONS`，为每段设置对应的 `SESSION` 并重启前端和后端。

```bash
SESSION=session-1
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$WS_DIR/src/RPGO/config/backend/outdoor.yaml" \
  registration_config:="$WS_DIR/src/RPGO/config/registration/outdoor.yaml" \
  adapter_config:="$ADAPTER_CONFIG" \
  descriptor_config:="$WS_DIR/src/RPGO/config/descriptor/outdoor.yaml" \
  use_sim_time:=true \
  rviz:=true rviz_config:="$WS_DIR/src/RPGO/ros2/rviz/$FRONTEND.rviz" \
  save_map_path:="$RUN/${SESSION}_optimized_map.pcd" save_map_on_shutdown:=true \
  session_dir:="$SESSIONS/$SESSION"
```

UrbanNav 本例使用室外 `outdoor.yaml` 配置（Super-LIO 使用其专用 adapter）。
SC 距离上限 `0.20`、SOLiD 相似度下限 `0.95`，源子图和当前帧覆盖率均须 `>80%`；
切换 SC 时加 `descriptor:=sc`。四类参数的分工和单位见 [RPGO 场景配置](../src/RPGO/README.md#室内--室外参数对比)。

### 回放与保存

终端 3 在 RPGO 打印 `Loop backend ready` 后开始回放。若正在录制 Session，请把 `URBANNAV_BAG` 设为与终端 2 当前 `SESSION` 对应的 bag 目录。

```bash
SESSION=session-1
URBANNAV_DATA="/path/to/urbannav_dataset"
URBANNAV_BAG="$URBANNAV_DATA/$SESSION"
ros2 bag play "$URBANNAV_BAG" \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

在 RViz 查看 `/lio_slam/path`、`/lio_slam/map` 和回环约束。播放结束后，等 RPGO 处理完再在终端 2 按 Ctrl+C，地图会保存到本次的 `save_map_path`。启用 `session_dir` 时，看到 `Saved complete session` 后再关闭前端。两段 Session 录制完成后，可复用第二节的 [多会话对齐步骤](#对齐已有-session)。也可以在运行时用服务保存地图。

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

## NCLT：SE(3)-LIO + RPGO，两期原始数据

前端标定、输入时间与运行参数见 [SE(3)-LIO](../src/Location/SE3LIO/README.md#parameters)，
后端适配、回环与地图保存见 [RPGO](../src/RPGO/README.md#parameters)。

本机 `/home/ros/dataset/NCLT` 包含：

| 日期 | 同步点云文件数 | 同步点云时间跨度 | 原始雷达数据 | IMU |
| --- | ---: | ---: | --- | --- |
| `2012-02-02` | 29,527 | 约 98.6 分钟 | `2012-02-02_vel/2012-02-02/velodyne_hits.bin` | `2012-02-02_sen/2012-02-02/ms25.csv` |
| `2012-02-18` | 26,930 | 约 89.9 分钟 | `2012-02-18_vel/2012-02-18/velodyne_hits.bin` | `2012-02-18_sen/2012-02-18/ms25.csv` |

这些是已解压的原始数据，不是 rosbag。目录内的 `publisher_ws` 已有一个同步点云发布器，
但官方 `velodyne_sync` 已做过运动补偿，并保存在车体坐标系中，不能按原始雷达帧
再次估算方位角时间、去畸变或套用雷达到 IMU 的外参。
这里使用工作区的 [nclt_se3_publisher.py](../tools/nclt_se3_publisher.py)，直接读取
`velodyne_hits.bin` 和 `ms25.csv`，不转换大体积 bag，也不使用数据集的里程计或真值。
格式、坐标系及标定依据为 [NCLT 官方文档](https://robots.engin.umich.edu/nclt/nclt.pdf)
Table 4、Table 8–9 和 Section 7.3。

发布器将原始包按 0.1 秒分组，保留包 UTIME，以包时间近似包内各点时间；
官方给出的单包采集跨度不超过 552.96 微秒，因此这仍是包级时间近似，并非逐激光束精确时间。
输出 PointCloud2 包含 `float32 time`、`float32 intensity` 和 `uint16 ring`。
雷达和 IMU 都用 `diag(1,-1,-1)` 转成 z 向上的坐标系；配套 `nclt.yaml` 的
`t_exts=[0.112,-0.176,0.247]` 和 `R_exts` 由官方标定变换复合得到。
本机旧同步发布器的 IMU 使用了不同的轴变换，不能混用它的 IMU 与这里的配置。

以下三个终端都从本工作区根目录加载 `install/setup.bash`，只启动一套数据发布器。
使用 NCLT 配置前先构建 RPGO。

```bash
colcon build --executor sequential --packages-select rpgo
```

无需编译数据目录中的 ROS 1 工具。

终端 1：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /home/ros/ros_ws/LIO-SLAM-ROS2/install/setup.bash

ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/nclt.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2，长时间室外建图选择 NCLT 专用后端、适配器和描述子，配准使用 NCLT 专用配置。
选择依据、当前坐标下的视场以及保守门槛见 [RPGO 的 NCLT 配置说明](../src/RPGO/README.md#nclt)。

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /home/ros/ros_ws/LIO-SLAM-ROS2/install/setup.bash
DATE=2012-02-02
mkdir -p "$PWD/maps/nclt"
RUN="$(mktemp -d "$PWD/maps/nclt/${DATE}_solid_XXXXXX")"

ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/nclt.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/se3_lio_nclt.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/nclt.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/nclt.yaml" \
  descriptor:=solid enable_loop_closing:=true graph_solver:=kimera_pcm \
  use_sim_time:=true rviz:=false \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/se3_lio.rviz" \
  session_dir:="$RUN/session" \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true
```

NCLT 配准配置使用 `coarse_registration_method: kiss_matcher`，先执行 KISS-Matcher 粗配准，粗解通过后执行一次 GICP 精配准。反向历史窗口已启用，查询软预算为 4000 ms。可追加 `coarse_registration_method:=none` 使用直接 GICP。 [RPGO 配准说明](../src/RPGO/README.md#回环粗配准和精配准)
默认不启动在线 RViz；保存地图后使用 [Open3D 全量查看](6.visualization.md)。
只对比 SC 时追加 `descriptor:=sc`，继续加载 NCLT 描述子文件，以保留两种导出描述子的正确几何。

交互式框选与调参可运行 `python3 tools/rpgo_offline_gui.py`，操作见 [离线 RPGO GUI](6.visualization.md#交互式离线-rpgo-gui)。

已有 Session 可直接使用缓存 PCD、描述子和原始位姿做离线补检与图校正，保留已有回环；
命令及前后对比输出见 [RPGO 离线 Session 校正](../src/RPGO/README.md#现有-session-离线回环补检与校正)。

终端 3，在 `Loop backend ready` 后发布：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /home/ros/ros_ws/LIO-SLAM-ROS2/install/setup.bash

python3 tools/nclt_se3_publisher.py \
  --dataset-root /home/ros/dataset/NCLT \
  --date 2012-02-02 --rate 1.0
```

先做短段检查时，在终端 3 追加 `--max-frames 200`；`--start-offset` 的单位是数据秒。
`--max-frames` 默认 `0`，即完整序列。1.0 是目标实时倍率，实际速度以发布器和前后端处理能力为准。
发布器输出 `Finished` 后等待前后端队列处理完成，再正常停止前端和 RPGO；
后端会保存 `$RUN/optimized_map.pcd` 和 `$RUN/session/`，包括局部点云、描述子和位姿图。

运行第二期时，先结束第一期的前端、后端和发布器，重新启动终端 1、2；
终端 2 改为 `DATE=2012-02-18`，终端 3 改为 `--date 2012-02-18`。
两期分别估计独立世界坐标系，不能只换日期并沿用前端状态；跨日期合并需在录制完毕后
另做 SessionAlign 多会话对齐，见第二节。短段接口验证不等同于完整序列精度或回环率评估。

原始格式检查：

```bash
python3 -m unittest tests.test_nclt_se3_publisher -v
```

## 四、参考地图重定位

停止当前建图后，用与采集传感器匹配的配置加载参考 PCD。以 UrbanNav 为例，`MAP` 填第三节保存的地图路径。重定位先从配套 RPGO Session 检索候选，再用 KISS-Matcher 粗配准和 CPU GICP 精配准。默认读取参考 PCD 同目录下的 `session/`。采样和验收参数见 [SuperLIO 参数说明](../src/Location/SuperLIO/README.md#执行入口与参数说明)。

```bash
MAP="/absolute/path/to/optimized_map.pcd"
RELOC_CFG="$PWD/src/Location/SuperLIO/config/relocation/relocation.yaml"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/urbannav.yaml" \
  relocation_config:="$RELOC_CFG" \
  map_path:="$MAP" use_sim_time:=true rviz:=true
```

另一个终端按第三节回放。重定位默认使用 IMU 消息中的融合姿态直接启动，支持 UrbanNav `session-2` 等移动片段。跟踪状态依次为 `WAITING_FOR_IMU_ORIENTATION`、`LOCAL_TRACKING`、`WORLD_MAP_TRACKING`。消息须包含有效的 Z 轴向上参考系姿态，零偏和初速度由重定位 YAML 设置。

终端出现 `Relocation coarse profile: method=kiss_matcher` 表示配置已加载。进入 `WORLD_MAP_TRACKING` 表示已对齐参考图并完成跟踪接管。

```bash
ros2 topic echo /lio/relocation/status \
  --qos-durability transient_local --qos-reliability reliable
```

如果 Session 位于其他目录，在启动命令中加 `reference_session:=...`，并确认 Session 的优化位姿与参考图位于同一坐标系。配置见 [SuperLIO README](../src/Location/SuperLIO/README.md)，理论见 [重定位数学说明](relocation_math.md)。

### NCLT 从指定时间重定位

在工作区根目录加载 ROS 2 和工作区环境，先启动重定位。`MAP` 指向此前保存的 NCLT 地图，默认使用地图同目录下的 `session/`，也可以用 `reference_session` 指定配套 RPGO Session。Super-LIO 先从 Session 检索候选地点，再做附近的点云配准。

```bash
MAP="$PWD/maps/nclt/2012-02-02_teaser/optimized_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/nclt_raw.yaml" \
  map_path:="$MAP" use_sim_time:=true rviz:=true
```

等参考图加载完成后，从另一个已加载环境的终端发布。这里从第 1200 秒开始，修改 `START` 即可切换测试起点。

```bash
DATASET=/home/ros/dataset/NCLT
START=1200
python3 tools/nclt_se3_publisher.py --dataset-root "$DATASET" \
  --date 2012-02-02 --start-offset "$START" --rate 1.0 --imu-orientation
```

`--start-offset` 以当日首个雷达包为零点，单位是数据秒。`--imu-orientation` 使用同一天的 `ms25_euler.csv`，为 Super-LIO 的默认 `imu_orientation` 模式提供姿态。进入 `LOCAL_TRACKING` 后可以看局部地图，进入 `WORLD_MAP_TRACKING` 后才算完成重定位。候选配准失败时，继续用后续扫描检索并重试。

### MCD 运动片段动态初始化与窗口重定位

MCD NTU 原始 Ouster IMU 使用 `dynamic` 启动。下面加载已有合并结果，先在固定局部系中维护最近 5 个成功跟踪帧，再后台检索与配准。参数含义见 [Super-LIO README](../src/Location/SuperLIO/README.md#执行入口与参数说明)，状态与配准流程见 [重定位指南](5.relocation.md)。

终端一启动重定位。`RUN` 指向已经完成合并的实验目录。

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source install/setup.bash
export OMP_NUM_THREADS=2
export OMP_WAIT_POLICY=PASSIVE
export RUN="$PWD/maps/MCD_full_20261216_retry"

ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/mcd_ouster_adaptive.yaml" \
  relocation_config:="$PWD/src/Location/SuperLIO/config/relocation/mcd_dynamic.yaml" \
  map_path:="$RUN/aligned/optimized_map.pcd" \
  reference_session:="$RUN/aligned" \
  imu_initialization_mode:=dynamic \
  window_size:=5 \
  use_sim_time:=true \
  rviz:=true
```

终端二从白天序列第 120 秒以 1 倍速回放。

```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/ros/dataset/MCD/ntu_day_10_os1_128 \
  --start-offset 120 \
  --rate 1.0 \
  --clock \
  --read-ahead-queue-size 100 \
  --topics /os_cloud_node/points /os_cloud_node/imu
```

`window_size:=5` 是整数帧数。初始化默认至少积累约 3 秒，通过检查后出现 `LOCAL_TRACKING`。
随后窗口随成功跟踪帧推进，配准日志中的 `frames` 最多为 5。
进入 `WORLD_MAP_TRACKING` 表示全局重定位完成。初始化通过后，候选或几何配准仍可能失败并继续重试。

使用更新地图时，将上述 `map_path` 和 `reference_session` 同时指向 `updated/` 中的对应文件和 Session。
夜间回放可改用 `ntu_night_04_os1_128`，从第 30 秒启动时设置 `--start-offset 30`。
目前动态初始化和窗口行为已有合成测试与短时局部跟踪验证，真实 MCD 的完整全局定位效果仍需实测。

## 五、独立查看 Scan Context

先按[一、环境与构建](#一环境与构建)显式构建 `scancontext_ros2`。话题、输出目录及 RViz 配置参数见 [Scan Context README](../src/Descriptor/SC/README.md#parameters)。

```bash
ros2 launch scancontext_ros2 visualize_descriptors.launch.py \
  input_topic:=/unilidar/cloud \
  output_dir:="$OUT/sc_$(date +%Y%m%d_%H%M%S)"
```

另开终端发布相应点云或播放包含该话题的 bag。节点保存逐帧描述子 CSV，并发布 `/scancontext/image`。无图形界面时使用同包的 `scancontext_extract.launch.py` 和相同参数。完整 Session 用第二节的 RPGO 命令录制。

## 六、离线大地图查看（Open3D）

保存的全局 PCD 默认使用 Open3D 独立查看器，不需要 ROS 点云发布器：

```bash
python3 tools/view_global_map.py /absolute/path/to/optimized_map.pcd
```

默认黑色背景、强度着色，直接加载 PCD 全部点，不降采样、不限制显示点数。
`T` 俯视、`R` 恢复视角、`I` 强度着色、`H` 高度着色、`Q` 关闭。
需要采样预览时才追加 `--voxel-size 1 --max-points 500000`。
Open3D 自动叠加对应的优化位姿、编号圆球及轨迹；左上角可实时调节点尺寸和不透明度。
全量地图命令、位姿格式、控件、NCLT/HBA 示例和 RViz/TF 配置见 [可视化指南](6.visualization.md)。

## 七、旧版命令迁移

| 以前的入口 | 当前常用入口 |
| --- | --- |
| `solid_ros solid.launch.py`，在线回环或录制 Session | `rpgo rpgo.launch.py`，用 `descriptor_config:=.../descriptor/solid.yaml`（Unitree 选 `solid_unitree.yaml`）和 `session_dir:=...` |
| `solid_multi_session align.launch.py` 或 `ltslam run.launch.py` | `ros2 launch session_align align.launch.py config:=...`，YAML 中选 `solid` 或 `ltslam` |
| 手动生成 Removert 参数里的扫描和位姿路径 | `ros2 launch session_align update.launch.py config:=...`，读取统一的 `alignment.yaml` |
| 统一对齐结果转 BA 并导出 PCD | `ros2 launch session_align ba.launch.py config:=...`，YAML 中选 `hba` 或 `balm2` |
| SuperLIO 旧 `slam.launch.py`、SE(3)-LIO 旧组合入口或前端参数 `enable_loop_backend` | 所选前端单独启动，回环统一用 `ros2 launch rpgo rpgo.launch.py` |
| 粗配准配置或命令行使用 `teaserpp` | YAML 和在线 Launch 改用 `kiss_matcher`，离线补检用 `--coarse-registration-method kiss_matcher`。自定义参数迁移见 [RPGO README](../src/RPGO/README.md#旧粗配准配置迁移) |

模块独立运行入口见 [SOLiD README](../src/Descriptor/SOLID/README.md) 和 [Removert 实现说明](3.lifelong_removert.md)。旧录制目录有完整扫描、描述子、时间戳和 g2o 时，可以直接进入第二节的对齐步骤。

### 已有合并结果直接运行 BA

SOLiD 和 LT-SLAM 的合并结果都可以从现有产物继续运行。

- 已有 Removert 生成的 `updated/update.yaml` 和 `stable_frames/` 时，直接启动 BA。
- 已有 `aligned/alignment.yaml` 时，从该清单运行一次 Removert 导出稳定帧，再启动 BA。可以跳过录制和对齐。 [地图更新命令](#用-removert-更新地图再运行-ba)

BA 使用逐帧稳定扫描及对应的位姿，所以需要保留结果清单引用的扫描和轨迹。把 `UPDATE_MANIFEST` 设为 Removert **结果目录**中的 `update.yaml` 的绝对路径。

```bash
UPDATE_MANIFEST="/path/to/updated/update.yaml"
BA_RUN="$(mktemp -d "$OUT/ba_resume.XXXXXX")"
METHOD=balm2  # 也可设为 hba

cat > "$BA_RUN/ba.yaml" <<YAML
method: $METHOD
update: "$UPDATE_MANIFEST"
output_dir: result
visualization: after
YAML

ros2 launch session_align ba.launch.py config:="$BA_RUN/ba.yaml"
```

输出写到 `$BA_RUN/result/`，包含 `final_map.pcd`、优化后轨迹和结果清单 `ba.yaml`。RViz 默认开启，可以切换优化前后的图层。BALM2 可改用 `visualization: live` 查看迭代，追加 `rviz:=false` 可关闭可视化。


## 八、其他功能包的独立运行

以下命令从工作区根目录、已加载 `install/setup.bash` 的终端运行。
占位输入须先按链接中的格式准备；这些入口分别执行，不是同一任务的连续步骤。

### 单个 RPGO Session 直接运行 HBA

准备工具和结果坐标约定见 [BA 指南](4.lidar_mapba.md)，
`total_layer_num`、线程、三种采样尺度及文件编号含义见 [HBA README](../src/BA/HBA/README.md#parameters)。
下面的四层配置针对本机 5006 帧 NCLT 输入，小序列按 README 减少层数。

```bash
SESSION=/absolute/path/to/recorded_session
HBA_DATA="$OUT/hba_$(date +%Y%m%d_%H%M%S)"
ros2 launch hba hba.launch.py \
  session_dir:="$SESSION" output_dir:="$HBA_DATA" save_map:=true \
  total_layer_num:=4 thread_num:=2 \
  downsample_size:=0.3 global_downsample_size:=0.5 \
  merged_downsample_size:=0.3 rviz:=false
```

完成后用第六节的 Open3D 查看 `$HBA_DATA/optimized_map.pcd`，显示阶段默认不降采样。

### KISS-ICP：纯 LiDAR 前端

先按[一、环境与构建](#一环境与构建)显式构建 `kiss_icp`。输入话题、TF 方向、YAML 优先级和算法参数见 [KISS-ICP ROS 2 README](../src/Location/KISS-ICP/ros/README.md#parameters)。

```bash
ros2 launch kiss_icp odometry.launch.py \
  topic:=/velodyne_points base_frame:=velodyne invert_odom_tf:=false \
  use_sim_time:=true visualize:=true
# 另一个终端回放
ros2 bag play /absolute/path/to/rosbag2 --clock --topics /velodyne_points
```

### ELite：首会话与后续会话

先按 [ELite 执行与参数](../src/Lifelong/ELitePP/README.md#parameters) 准备两份配置，
首会话不填 `settings.prev_output_dir`，后续会话指向首轮结果并提供初始变换。

```bash
ros2 launch elite run.launch.py config:=/absolute/path/to/first.yaml rviz:=false
# 首轮成功后再运行
ros2 launch elite run.launch.py config:=/absolute/path/to/next.yaml rviz:=false
```

### LAMM：多会话合并、结果导出与动态点清理

先按 [LAMM 输入与算法配置](../src/Lifelong/LAMM/README.md#合并配置文件与参数说明)
准备编号 PCD 目录与位姿。Launch 参数见 [btc_loop README](../src/Lifelong/LAMM/btc_test-master/README.md#parameters)。

```bash
LAMM_DATA=/absolute/path/to/prepared_lamm_sessions
LAMM_CONFIG="$WS_DIR/src/Lifelong/LAMM/btc_test-master/config/merge_outdoor.yaml"
ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$LAMM_DATA" data_num:=2 is_body:=true \
  setting_path:="$LAMM_CONFIG" icp_threshold:=0.3 rviz:=false
# 合并成功后导出 result.pcd
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$LAMM_DATA" load_dir:="$LAMM_DATA" data_num:=2 \
  is_body:=true is_rgb:=false setting_path:="$LAMM_CONFIG" rviz:=false
```

`is_body:=true` 要求输入扫描在局部系；世界系扫描使用 `false`，合并与导出保持一致。
动态点清理是单独入口，输入改为 `pose.txt + pcd/`，时间戳单位、两种配置文件与输出目录见
[m_detector README](../src/Lifelong/LAMM/M-detector/README.md#parameters)：

```bash
ros2 launch m_detector load_cloud_rgb.launch.py \
  load_dir:=/absolute/path/to/removal_data is_rgb:=false rviz:=false
```

### OpenLMM：JSON 配置与 action 执行

先按 [JSON 配置指南](../src/Lifelong/uni-mapper/README.md#多会话合并配置与参数说明)
准备完整配置目录。Launch 与 action 参数见 [ROS 适配器 README](../src/Lifelong/uni-mapper/ros/README.md#parameters)。

```bash
ros2 launch open_lmm_ros open_lmm_rviz.launch.py \
  config_path:=/absolute/path/to/openlmm_config use_rviz:=false
# 另一个已加载工作区的终端提交任务
ros2 action send_goal /open_lmm_ros/execute \
  open_lmm_ros/action/ExecutePipeline '{kind: 0}' --feedback
```

启动节点不自动运行流程；`use_rviz:=true` 时也可在 OpenLMM Control 面板发起任务。


### 单个 RPGO Session 直接运行 BA

HBA 与 BALM2 现均支持 `session_dir:=/absolute/path/to/session`，直接读取 `Scans/` 和
`optimized_poses.txt`，无需转换脚本。也可指定包含 `session/` 的运行目录。
完整命令、输出与 NCLT 分层参数见 [BA 指南](4.lidar_mapba.md#单个-rpgo-session-直接运行-hba--balm2)，
参数说明见 [HBA](../src/BA/HBA/README.md#直接读取-rpgo-session) 和
[BALM2](../src/BA/BALM/README.md#直接读取-rpgo-session)。
