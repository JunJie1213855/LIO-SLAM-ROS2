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

首次拉取源码时初始化子模块，首次构建或删除 `install/` 后安装 TEASER++。需要预装 PCL、Eigen、GTSAM、yaml-cpp、glog、gflags、OpenMP、OpenCV、Livox 驱动和 BALM2 所需的 Ceres。离线脚本需要 NumPy、PyYAML 和 SciPy，点云查看器另需 Open3D。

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

示例的录制数据位于 `$UNITREE_DATA/session-1` 和 `$UNITREE_DATA/session-`。只在录制时播放 bag。已有完整 Session 可以直接跳到[对齐已有 Session](#对齐已有-session)。

### 启动 SuperLIO 前端

在终端 1 启动前端。

```bash
SENSOR_CONFIG="$WS_DIR/src/Location/SuperLIO/config/common/unitree_l1.yaml"
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$SENSOR_CONFIG" \
  use_sim_time:=true rviz:=false
```

SuperLIO 的连续位姿在 `/lio/odom`，本例用 `/lio/cloud_world_dense` 提供去畸变扫描。`/lio/local_map` 是用于显示的局部体素地图。使用 SE(3)-LIO 时对应 `/local/odometry`、`/local/cloud_registered_body` 和 `/local/map`，组合启动见第三节。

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
  adapter_config:="$PWD/src/RPGO/config/unitree_l1.yaml" \
  descriptor:=solid session_dir:="$SESSIONS/$SESSION" \
  use_sim_time:=true rviz:=true
```

`descriptor:=sc` 选 Scan Context，也可编辑 RPGO YAML 的 `descriptor`。只录制而不启用单会话闭环时，加 `enable_loop_closing:=false`。两种录制方式都会保存 SC 和 SOLiD 描述子。更换传感器时，将 adapter 的 `body_from_sensor` 和 SOLiD 视场参数与前端配置对齐。

终端 3 等 `Loop backend ready` 后播放对应的数据。第二次也把这里的 `SESSION` 改为 `session-`：

```bash
SESSION=session-1
UNITREE_DATA="/path/to/unitree_dataset"
ros2 bag play "$UNITREE_DATA/$SESSION" \
  --clock --rate 0.5 --topics /unilidar/cloud /unilidar/imu
```

每段播放结束后等待后端处理完成，在终端 2 正常按 Ctrl+C。确认出现 `Saved complete session` 后，再停止终端 1 的 SuperLIO。下一段重新启动前端和 RPGO。每个完整 Session 下有 `Scans/`、`SCDs/`、`SOLiDs/`、`times.txt` 和 `singlesession_posegraph.g2o`。

若对齐时报缺少 `singlesession_posegraph.g2o`，先核对输入路径和录制终端的保存日志。录制未完成时，重新录制缺失的那一段。

### 对齐已有 Session

在桌面环境可用窗口选择算法、添加会话和设置输出目录，运行时看日志，完成后打开双色点云。见 [SessionAlign 桌面界面](../src/Lifelong/SessionAlign/README.md#桌面界面)。

```bash
ros2 run session_align session_align_gui
```

在终端使用同一套对齐流程时，按下面的配置继续。

如果刚录完，留在终端 2，直接沿用上一步的 `RUN` 和 `SESSIONS`，跳过下面这个代码块。只有复用以前的录制时才重新设置路径。把 `SESSIONS` 指向实际包含 `session-1/Scans` 和 `session-/Scans` 的目录。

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

ros2 run session_align session_align --config "$RUN/align.yaml"
```

将 `method` 改为 `solid` 即使用 SOLiD 多会话算法。对比两种算法时用相同输入和不同的 `output_dir`。第一项是参考会话。LT-SLAM 接受同一父目录的一对会话，SOLiD 可对齐多个与参考会话有重叠的查询会话。可选 `algorithm_config` 指向所选算法自己的参数 YAML。

输出为 `aligned/alignment.yaml` 和 `aligned/poses/<会话名>.txt`。清单记录原扫描路径、约束数和对齐状态，位姿为共同坐标系下的 KITTI 12 列格式。查看重叠区域的墙面、柱子和地面是否重合：

```bash
/usr/bin/python3 tools/view_ltmapper.py --alignment "$RUN/aligned/alignment.yaml"
```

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

/usr/bin/python3 tools/session_map.py update \
  --alignment "$RUN/aligned/alignment.yaml" \
  --params-file "$RUN/removert.yaml" --output "$RUN/updated"
```

已有传感器参数可直接传给 `--params-file`，确认参考会话的 `start_idx` / `end_idx`。有多个查询会话时用 `--query` 选一个进行双会话更新。输出包括 `updated_map.pcd`、变化扫描、稳定局部观测及 `update.yaml`。做变化检测优先使用单扫描关键帧，旧版累积子图会把多个传感器观测位置合在一起。

已有输出时，直接打开点云查看器。也可以给上面的 `update` 命令追加 `--view`，保存后自动打开窗口。

```bash
/usr/bin/python3 tools/view_removert.py --update "$RUN/updated"
```

在窗口右侧单独开关 HD、LD、Strong PD、Strong ND、Weak PD 和 Weak ND。PD 表示查询会话中新出现的点，ND 表示参考会话中后来消失的点。LD 是 PD 与 ND 的总览，默认关闭，避免与四种细分类重叠。灰色更新地图可作为底图。查看器需要 Open3D 和桌面环境。

示例用 `keyframe_gap: 3` 降低投影阶段同时保留的扫描数量。遇到 `SIGKILL: 9` 时，可用 `journalctl -k -n 100 --no-pager` 检查内核是否有 `Out of memory` 记录。若已确认内存不足，可将 `keyframe_gap` 调到 5，代价是地图覆盖和可用于 BA 的帧可能减少。

等更新命令打印 `Saved to .../updated`，确认存在 `updated/update.yaml` 后，再选一种 BA。要比较两者时，可对同一个 `update.yaml` 各运行一次。

```bash
/usr/bin/python3 tools/session_map.py ba \
  --update "$RUN/updated/update.yaml" --method hba --output "$RUN/ba_hba"
```

```bash
/usr/bin/python3 tools/session_map.py ba \
  --update "$RUN/updated/update.yaml" --method balm2 --output "$RUN/ba_balm2"
```

HBA 默认两层，至少需要 51 个参与优化的稳定帧。BALM2 可用 `--stride` 控制规模，平面支持不足时用 `--min-points` 排除点数过少的帧，并调整 `--voxel`。在旧版 Unitree 累积子图上验证时，BALM2 使用了 `--stride 2 --min-points 6000 --voxel 1.0`，单扫描每帧的点数不同，需按实际数据设置。

BA 后自动用更新位姿重跑 Removert。最终地图在 `ba_hba/final_map.pcd` 或 `ba_balm2/final_map.pcd`，优化后轨迹在对应的 `poses/` 下。

BALM2 可选实时或完成后查看。给原 BA 命令加 `--view live`，窗口随求解器迭代刷新入选稳定帧的抽样点云和轨迹。给命令加 `--view after` 或 `--view`，会在最终地图保存后打开对比窗口。HBA 同样支持 `--view after`。

有现成 BA 输出时可直接查看，不会重新求解：

```bash
/usr/bin/python3 tools/view_ba.py --ba "$RUN/ba_balm2"
```

在对比窗口右侧开关优化前后的地图和轨迹。位置变化统计按两次导出的逐帧轨迹计算。若移动了原 Removert 输出，追加 `--update "$RUN/updated/update.yaml"` 指定新位置。

## 三、UrbanNav 在线回环与地图保存

将 `URBANNAV_BAG` 设为实际的 UrbanNav bag 目录，话题为 `/velodyne_points` 和 `/imu/data`。选择以下一种启动方式。

### 选用 SE(3)-LIO

终端 1 启动 SE(3)-LIO、RPGO 和 RViz。

```bash
RUN="$OUT/urbannav_se3_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
ros2 launch rpgo se3_lio.launch.py \
  descriptor:=sc use_sim_time:=true rviz:=true \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true
```

默认使用 UrbanNav Velodyne 配置、CPU VGICP 和 Kimera PCM3D + LM。需要 SOLiD 检索时改为 `descriptor:=solid`，需要保存完整会话时加 `session_dir:="$RUN/session"`。SE(3)-LIO 的 UrbanNav adapter 已配置外参，换传感器时需一同更新。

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
  registration_config:="$PWD/src/RPGO/config/loop_outdoor_gicp.yaml" \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true
```

### 回放与保存

另开终端，看到 `Loop backend ready` 后播放：

```bash
URBANNAV_BAG="/path/to/urbannav_rosbag2_directory"
ros2 bag play "$URBANNAV_BAG" \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

在 RViz 查看 `/lio_slam/path`、`/lio_slam/map` 和回环约束。播放结束并等待后端处理完成后，正常退出 RPGO，地图保存到该后端终端的 `$RUN/optimized_map.pcd`。也可在运行时手动保存：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

可用以下短段回放检查 SE(3)-LIO 的输入、帧同步、局部地图与 RPGO PCD 保存。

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
| `solid_multi_session align.launch.py` 或 `ltslam run.launch.py` | `ros2 run session_align session_align --config ...`，YAML 中选 `solid` 或 `ltslam` |
| 手动生成 Removert 参数里的扫描和位姿路径 | `tools/session_map.py update --alignment ...`，读取统一的 `alignment.yaml` |
| 统一对齐结果转 BA 并导出 PCD | `tools/session_map.py ba --update ... --method hba` 或 `balm2` |
| SuperLIO 旧 `slam.launch.py` 或前端参数 `enable_loop_backend` | 前端单独启动，回环用 `rpgo.launch.py` 或 SE(3)-LIO 组合入口 |

模块独立运行入口见 [SOLiD README](../src/Descriptor/SOLID/README.md) 和 [Removert 实现说明](3.lifelong_removert.md)。旧录制目录有完整扫描、描述子、时间戳和 g2o 时，可以直接进入第二节的对齐步骤。

### 已有 SOLiD 结果直接运行 BA

已有旧版 `*_aligned_tum.txt` 且只想做几何 BA 时，可直接转换并选择下面的一条 BA 命令。转换目录须是新目录：

```bash
BA_INPUT="$OUT/legacy_ba_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 tools/solid2ba.py \
  --input "$OUT/unitree_solid" --aligned-dir "$OUT/unitree_solid/aligned" \
  --output "$BA_INPUT" --sessions session-1 session-
```

```bash
ros2 launch hba hba.launch.py \
  data_path:="$BA_INPUT/hba" pcd_name_fill_num:=6 total_layer_num:=2 thread_num:=4
```

```bash
ros2 launch balm2 benchmark_realworld.launch.py \
  file_path:="$BA_INPUT/balm" output_poses:="$BA_INPUT/balm_optimized.txt" \
  voxel_size:=2.0 rviz:=true interactive:=false keep_alive:=true
```

HBA 在转换目录内写 `pose.json`，初值保留为 `pose_initial.json`。BALM2 通过 `output_poses` 写 KITTI 12 列位姿，并可在 RViz 查看结果。需要稳定观测筛选和最终地图 PCD 时，按第二节使用 Removert 和统一 BA 工具。
