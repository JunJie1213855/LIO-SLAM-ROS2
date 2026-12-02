# Quickstart

第一次使用先按[一、环境与构建](#一环境与构建)准备工作区。要录制、合并并更新地图，从[二、Unitree 四阶段流程](#二unitree-四阶段流程)开始。只想看在线回环并保存 PCD，可直接用[三、UrbanNav 在线回环与地图保存](#三urbannav-在线回环与地图保存)。

从仓库内启动 Bash，将数据集变量赋值为实际目录。每个终端各自加载工作区和所需变量。同一棵 TF 树只启动一个在线回环后端。

## 一、环境与构建

在未加载旧工作区的新终端执行。

```bash
# 工作目录
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"

# ros 环境
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"

# livox 雷达环境
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"

# 正式编译
git submodule update --init --recursive
/usr/bin/python3 tools/build_teaserpp.py --jobs 1
MAKEFLAGS=-j2 colcon build --executor sequential
source install/setup.bash
```

首次拉取源码时初始化子模块，首次构建或删除 `install/` 后安装 TEASER++。需要预装 PCL、Eigen、GTSAM、yaml-cpp、glog、gflags、OpenMP、OpenCV、Livox 驱动和 BALM2 所需的 Ceres。离线 launch 的处理模块需要 NumPy、PyYAML 和 SciPy，向 RViz 发布离线点云还需要 Open3D。

`colcon_defaults.yaml` 统一包发现、Release、symlink-install 和 GTSAM/RPATH。若旧的 `build/rpgo` 仍引用 `src/Location/RPGO`，迁移后第一次构建加 `--cmake-clean-cache`。平时增量构建可重复执行构建命令。默认构建 11 个 ROS 2 包，GLIM 为可选工程。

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

### 启动 SuperLIO 前端

在终端 1 启动前端。

```bash
SENSOR_CONFIG="$WS_DIR/src/Location/SuperLIO/config/common/unitree_l1.yaml"
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$SENSOR_CONFIG" \
  use_sim_time:=true rviz:=false
```

SuperLIO 的连续位姿在 `/lio/odom`，本例用 `/lio/cloud_world_dense` 提供去畸变扫描。`/lio/local_map` 是用于显示的局部体素地图。SE(3)-LIO 的对应话题及独立启动命令见[第三节](#三urbannav-在线回环与地图保存)。

### 录制两段 Session

终端 2 在第一次录制前设置任务目录。后续同一任务复用这个 `RUN`。切换终端时把打印的绝对路径重新赋给 `RUN`。

```bash
export RUN="$OUT/unitree_$(date +%Y%m%d_%H%M%S)"
export SESSIONS="$RUN/sessions"
echo "$RUN"
```

终端 2 首次使用 `SESSION=session-1`。第二次改为 `SESSION=session-2`，再执行同一条启动命令：

```bash
SESSION=session-1
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/unitree_slam.yaml" \
  registration_config:="$PWD/src/RPGO/config/loop_indoor_gicp.yaml" \
  adapter_config:="$PWD/src/RPGO/config/superlio_unitree.yaml" \
  descriptor:=solid session_dir:="$SESSIONS/$SESSION" \
  use_sim_time:=true rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/superlio.rviz"
```

`descriptor:=sc` 选 Scan Context，也可编辑 RPGO YAML 的 `descriptor`。只录制而不启用单会话闭环时，加 `enable_loop_closing:=false`。两种录制方式都会保存 SC 和 SOLiD 描述子。更换传感器时，将 adapter 的 `body_from_sensor` 和 SOLiD 视场参数与前端配置对齐。

终端 3 等 `Loop backend ready` 后播放对应的数据。第二次也把这里的 `SESSION` 改为 `session-2`。

```bash
SESSION=session-1
UNITREE_DATA="/path/to/unitree_dataset"
ros2 bag play "$UNITREE_DATA/$SESSION" \
  --clock --rate 0.5 --topics /unilidar/cloud /unilidar/imu
```

每段播放结束后等待后端处理完成，在终端 2 正常按 Ctrl+C。确认出现 `Saved complete session` 后，再停止终端 1 的 SuperLIO。下一段重新启动前端和 RPGO。每个完整 Session 下有 `Scans/`、`SCDs/`、`SOLiDs/`、`times.txt` 和 `singlesession_posegraph.g2o`。

若对齐时报缺少 `singlesession_posegraph.g2o`，先核对输入路径和录制终端的保存日志。录制未完成时，重新录制缺失的那一段。

### 对齐已有 Session

三个离线阶段统一用已有的 `session_align` 包启动。每阶段传入一个 YAML，文件中的相对路径以该 YAML 所在目录为基准。默认打开 RViz，在任一命令末尾加 `rviz:=false` 即可在无桌面环境运行。每次计算使用新的输出目录。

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

将 `method` 改为 `solid` 即使用 SOLiD 多会话算法。对比两种算法时用相同输入和不同的 `output_dir`。第一项是参考会话。LT-SLAM 接受同一父目录的一对会话，SOLiD 可对齐多个与参考会话有重叠的查询会话。可选 `algorithm_config` 指向所选算法自己的参数 YAML。

输出为 `aligned/alignment.yaml` 和 `aligned/poses/<会话名>.txt`。清单记录原扫描路径、约束数和对齐状态，位姿为共同坐标系下的 KITTI 12 列格式。RViz 显示参考与查询会话的点云及轨迹，可检查墙面、柱子和地面在重叠区是否重合。

### 用 Removert 更新地图，再运行 BA

以下命令接上一步。若对齐时改了 `output_dir`，也同步替换命令中的 `alignment.yaml` 路径。Unitree L1 示例按参考会话帧数和雷达视场生成本次 Removert 参数：

```bash
/usr/bin/python3 - "$RUN" <<'PY'
from pathlib import Path
import sys
import yaml

run = Path(sys.argv[1])
alignment = yaml.safe_load((run / "aligned/alignment.yaml").read_text())
reference = alignment["sessions"][alignment["reference_session"]]
template = Path("src/Lifelong/LT-Mapper/ltremovert/config/params_ltmapper.yaml")
config = yaml.safe_load(template.read_text())
config["/**"]["ros__parameters"].update(
    start_idx=0, end_idx=reference["keyframes"] - 1,
    sequence_vfov=180.0, keyframe_gap=3, num_omp_cores=4,
)
(run / "removert.yaml").write_text(yaml.safe_dump(config))
PY

cat > "$RUN/update.yaml" <<'YAML'
alignment: aligned/alignment.yaml
params_file: removert.yaml
output_dir: updated
YAML

ros2 launch session_align update.launch.py config:="$RUN/update.yaml"
```

`update.yaml` 是本次任务的输入配置，`updated/update.yaml` 是成功后供 BA 使用的结果清单。多个查询会话时，在输入配置中加 `query: 会话名`。RViz 中可以单独开关更新地图、HD、LD 和四种 Strong/Weak PD/ND 图层。LD 总览默认关闭，以便观察细分类。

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

### 选用 SE(3)-LIO

终端 1 启动 SE(3)-LIO 前端。UrbanNav 需要 `LIDAR_TYPE=velodyne` 的构建。

```bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/urbannav.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2 第一次录制时设置任务目录。

```bash
RUN="$OUT/urbannav_se3_$(date +%Y%m%d_%H%M%S)"
SESSIONS="$RUN/sessions"
mkdir -p "$SESSIONS"
```

在终端 2 启动 RPGO 和 RViz。录制同一任务的多段数据时，复用 `RUN` 和 `SESSIONS`，每段设置对应的 `SESSION` 并重启前端和后端。

```bash
SESSION=session-2
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/slam.yaml" \
  registration_config:="$PWD/src/RPGO/config/loop_outdoor_gicp.yaml" \
  adapter_config:="$PWD/src/RPGO/config/se3_lio.yaml" \
  descriptor:=solid use_sim_time:=true \
  rviz:=true rviz_config:="$PWD/src/RPGO/ros2/rviz/se3_lio.rviz" \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true \
  session_dir:="$SESSIONS/$SESSION"
```

此例使用 SOLiD 和 CPU VGICP。前端发布 `/local/odometry`、`/local/cloud_registered_body` 和 `/local/map`。UrbanNav adapter 已配置外参，换传感器时需一同更新。同一任务内若要保留每段的独立 PCD，可将 `save_map_path` 设为 `$RUN/${SESSION}_optimized_map.pcd`。

### 选用 SuperLIO

终端 1 启动前端。

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/vlp32.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2 启动 RPGO。

```bash
RUN="$OUT/urbannav_superlio_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
ros2 launch rpgo rpgo.launch.py \
  descriptor:=solid use_sim_time:=true rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/superlio.rviz" \
  registration_config:="$PWD/src/RPGO/config/loop_outdoor_gicp.yaml" \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true
```

### 回放与保存

终端 3 在 RPGO 打印 `Loop backend ready` 后开始回放。若正在录制 Session，请把 `URBANNAV_BAG` 设为与终端 2 当前 `SESSION` 对应的 bag 目录。

```bash
URBANNAV_BAG="/path/to/urbannav_rosbag2_directory"
ros2 bag play "$URBANNAV_BAG" \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

在 RViz 查看 `/lio_slam/path`、`/lio_slam/map` 和回环约束。播放结束后，等 RPGO 处理完再在终端 2 按 Ctrl+C，地图会保存到本次的 `save_map_path`。启用 `session_dir` 时，看到 `Saved complete session` 后再关闭前端。也可以在运行时用服务保存地图。

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

也可以用短段回放脚本验证 SE(3)-LIO 的输入、帧同步、局部地图与 RPGO PCD 保存。脚本独立启动前后端和回放，并分别保存日志。

```bash
URBANNAV_BAG="/path/to/urbannav_rosbag2_directory"
/usr/bin/python3 src/RPGO/ros2/test/se3_lio_urbannav_smoke.py --bag "$URBANNAV_BAG" --seconds 20 --rate 0.5
```

## 四、参考地图重定位

停止当前建图后，用与采集传感器匹配的配置加载参考 PCD。以 UrbanNav 为例，`MAP` 填第三节保存的 PCD 绝对路径：

```bash
MAP="/absolute/path/to/optimized_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/vlp32.yaml" \
  map_path:="$MAP" use_sim_time:=true rviz:=true
```

另一个终端按第三节回放。先保持短暂静止完成 IMU 初始化，跟踪状态依次为 `WAITING_FOR_STATIONARY_IMU`、`LOCAL_TRACKING`、`WORLD_MAP_TRACKING`。

```bash
ros2 topic echo /lio/relocation/status \
  --qos-durability transient_local --qos-reliability reliable
```

参考图也可以是第四阶段输出的 `final_map.pcd`。配置与 `/initialpose` 用法见 [SuperLIO README](../src/Location/SuperLIO/README.md)，理论见 [重定位数学说明](relocation_math.md)。

## 五、独立查看 Scan Context

```bash
ros2 launch scancontext_ros2 visualize_descriptors.launch.py \
  input_topic:=/unilidar/cloud \
  output_dir:="$OUT/sc_$(date +%Y%m%d_%H%M%S)"
```

另开终端发布相应点云或播放包含该话题的 bag。节点保存逐帧描述子 CSV，并发布 `/scancontext/image`。无图形界面时使用同包的 `scancontext_extract.launch.py` 和相同参数。完整 Session 用第二节的 RPGO 命令录制。

## 六、GLIM 多会话合并（可选）

GLIM 位于 `src/Lifelong/glim`，默认由 `COLCON_IGNORE` 排除。已安装兼容的 gtsam_points、Iridescence 等依赖，并已有原生 GLIM dump 时，可单独启用 Viewer：

```bash
mv src/Lifelong/glim/COLCON_IGNORE src/Lifelong/glim/COLCON_IGNORE.disabled
colcon build --executor sequential --packages-select glim
source install/setup.bash
ros2 run glim offline_viewer "$OUT/session-1_dump"
```

Viewer 的配准与合并操作见 [GLIM 合并说明](../src/Lifelong/glim/docs/mapping_merge_pipeline.md)。将合并结果保存到 `$OUT/merged_dump` 后，可导出点云：

```bash
/usr/bin/python3 tools/glim2lio.py \
  --dump "$OUT/merged_dump" --out "$OUT/merged_export" \
  --global-cloud --global-voxel-size 0.2
```

输出为 `$OUT/merged_export/merged.pcd`。当前 `tools/lio2glim.py` 仍需适配新版源码路径。手中的数据是 RPGO 或旧 SOLiD Session 时，使用第二节的统一对齐入口。恢复默认构建范围时将 `COLCON_IGNORE.disabled` 改回 `COLCON_IGNORE`。

## 七、旧版命令迁移

| 以前的入口 | 当前常用入口 |
| --- | --- |
| `solid_ros solid.launch.py`，在线回环或录制 Session | `rpgo rpgo.launch.py`，用 `descriptor:=solid` 和 `session_dir:=...` |
| `solid_multi_session align.launch.py` 或 `ltslam run.launch.py` | `ros2 launch session_align align.launch.py config:=...`，YAML 中选 `solid` 或 `ltslam` |
| 手动生成 Removert 参数里的扫描和位姿路径 | `ros2 launch session_align update.launch.py config:=...`，读取统一的 `alignment.yaml` |
| 统一对齐结果转 BA 并导出 PCD | `ros2 launch session_align ba.launch.py config:=...`，YAML 中选 `hba` 或 `balm2` |
| SuperLIO 旧 `slam.launch.py`、SE(3)-LIO 旧组合入口或前端参数 `enable_loop_backend` | 所选前端单独启动，回环统一用 `ros2 launch rpgo rpgo.launch.py` |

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
