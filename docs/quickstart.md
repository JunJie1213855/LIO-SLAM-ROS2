# Quickstart

推荐使用[四阶段流程](#四阶段流程)，从 LIO 和 RPGO 录制到多会话对齐、地图更新与 BA。现有的独立模块入口和示例保留在后续章节。

| 目标 | 阅读顺序 | 当前入口 |
| --- | --- | --- |
| 先看在线回环与优化 PCD | 第 0、4 节 | SuperLIO 或 SE3LIO + RPGO |
| 录制与合并两段 Unitree 数据 | 第 0、2、3 节 | SuperLIO + SOLiD 录制 → SOLiD 对齐 |
| 对同一批 session 做长期建图 | 第 2、8 节及 [LT-Mapper 指南](lt_mapper_lifelong.md) | LT-SLAM → Removert |
| 合并后做几何 BA | 第 5 节 | `solid2ba.py` → HBA / BALM2 |
| 使用参考 PCD 定位 | 第 7 节 | SuperLIO 重定位 |

一次在线流程只启动所选后端，避免 RPGO 和 SOLiD 同时向同一 TF 树发布校正。RPGO 的 `descriptor` 可选 `sc` 或 `solid`。离线对齐在 SOLiD 和 LT-SLAM 中另选一种。

以下路径对应本机，其他机器请替换工作区、驱动和数据集路径。所有运行命令均由用户执行；无需额外的 SOLiD/HBA 环境脚本。

## 0. 环境与构建

在未加载旧工作区的新终端中执行：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.sh
source /home/ros/ros_ws/livox_ros/install/setup.sh

# 首次获取代码时初始化保留的 TEASER++ / fast_gicp 子模块
# 已有本地修改时，先检查 git status 再更新子模块。
git submodule update --init --recursive

# 首次构建，或删除 install/ 后重新安装 TEASER++
python3 tools/build_teaserpp.py --jobs 1
colcon build --executor sequential
source install/setup.sh
```

PCL、Eigen、GTSAM、yaml-cpp、glog、gflags、OpenMP 和 Livox 驱动需预先安装；BALM2 另需 Ceres。后面的 BA 格式转换使用 Python NumPy、SciPy，GLIM 点云转换另需 Open3D。TEASER++ 助手会获取固定版本的传递依赖，删除 `build/` 后再次运行可能需要联网。

`colcon_defaults.yaml` 自动设置包发现、Release、symlink-install 和 GTSAM/RPATH。本机 GTSAM 使用 `/usr/local/lib/cmake/GTSAM`，不要给不同包混用 Humble 和 `/usr/local` 两套 ABI。命令行 `--cmake-args` 会替换默认列表；需要调整选项时优先修改默认配置并保留 ABI/RPATH 设置。

日常增量构建：

```bash
colcon build --executor sequential
```

`--executor sequential` 只限制包间并行；内存有限时用 `MAKEFLAGS=-j2 colcon build --executor sequential` 限制包内 make 并行度。从旧布局迁移后首次加 `--cmake-clean-cache`；本机已完成迁移编译，无需每次清缓存。`colcon list` 应发现 `super_lio_slam`、`se3_lio`、`rpgo`、`scancontext_ros2`、`solid_ros`、`solid_multi_session`、`ltslam`、`session_align`、`removert`、`hba`、`balm2` 共 11 个包。GLIM 默认由 `COLCON_IGNORE` 排除，见第 6 节。

### 每个运行终端的公共环境

后续每个终端先执行以下命令，确保 `$OUT` 指向相同目录：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.sh
export OUT="$PWD/maps"
mkdir -p "$OUT"
```

每次重跑请使用新的 session、对齐和 BA 输出目录，避免混入旧文件。播放下一会话前重启前端和后端，防止时间回退或状态延续。仿真时间示例使用通用 `lio.launch.py`，它显式支持 `use_sim_time` 和 `downsample_mode`；传感器快捷 launch 当前只转发部分参数。

### 可选：jemalloc 内存分配器

算法默认使用系统分配器。安装 `libjemalloc-dev` 后，在根目录 `colcon_defaults.yaml` 的 `build.cmake-args` 中追加 `-DWITH_JEMALLOC=ON`，再执行普通构建。恢复默认时改为 `OFF`。此选项为支持它的算法节点直接链接分配器，不需要 `LD_PRELOAD`；它不能替代内存泄漏修复或大窗口 BA 的内存规划。

## 四阶段流程

这条路线分别使用 RPGO、SessionAlign、Removert 和 BA 的配置或参数。先按第 0 节构建并加载环境。

### 1. 启动 LIO 前端

可以分别启动 SuperLIO / SE3LIO，也可以使用 RPGO 提供的组合 launch。两个前端继续发布连续里程计和去畸变扫描，RPGO 通过话题适配接入。下面用 Unitree L1 举例。在每段 bag 前重新启动前端和回环节点，第一段用 `firstpart`，第二段用 `secondpart`。

### 2. 用 RPGO 回环并录制 Session

终端 1 启动前端：

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/unitree_l1.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2 启动后端。两段采集使用同一个新的 `RUN`，每段使用不同的 `SESSION`：

```bash
export RUN="$PWD/maps/pipeline_$(date +%Y%m%d_%H%M%S)"
SESSION=firstpart
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/unitree_slam.yaml" \
  adapter_config:="$PWD/src/RPGO/config/unitree_l1.yaml" \
  descriptor:=solid session_dir:="$RUN/sessions/$SESSION" \
  use_sim_time:=true rviz:=true
```

终端 3 按第 2 节播放对应的 bag。播放完成后先正常 Ctrl-C 退出 RPGO，确认日志出现 `Saved complete session`，再停止前端。第二段复用原 `RUN`，把 `SESSION` 改为 `secondpart` 后重新启动。需要 SC 在线检索时用 `descriptor:=sc` 或编辑 RPGO YAML。要只录制 Session，可设 `enable_loop_closing:=false`。每个完整 Session 均含独立局部扫描、两种描述子、时间戳和 g2o。首次录制前检查 `body_from_sensor` 和 SOLiD 视场配置与传感器一致。

使用 SE3LIO 的 UrbanNav 配置时，可启动 `ros2 launch rpgo se3_lio.launch.py` 并传入同样的 `descriptor` 与 `session_dir`；其默认 RPGO adapter 包含 UrbanNav 外参。更换前端传感器配置时同步更新 adapter 外参。

### 3. 选择多会话对齐方法

新建 `$RUN/align.yaml`。已有第 2 节录制的旧 Session 也能直接填入绝对路径：

```bash
cat > "$RUN/align.yaml" <<EOF_ALIGN
method: ltslam
sessions:
  - "$RUN/sessions/firstpart"
  - "$RUN/sessions/secondpart"
output_dir: "$RUN/aligned"
EOF_ALIGN

ros2 run session_align session_align --config "$RUN/align.yaml"
```

`method: solid` 使用 SOLiD 多会话算法。要对比另一个算法，用同一批 Session 和新的 `output_dir`。可选 `algorithm_config` 指向该算法原有的参数文件。LT-SLAM 接受同一父目录中的一对会话，SOLiD 可指定多个查询会话。第一项始终是参考会话。

两条方法都输出 `alignment.yaml`（原 Session 路径、对齐状态与约束数）和 `poses/<会话名>.txt`（公共地图坐标系中的逐帧 KITTI 位姿）。未对齐会话没有可供下游使用的轨迹。可用离线查看器检查重叠区域：

```bash
/usr/bin/python3 tools/view_ltmapper.py --alignment "$RUN/aligned/alignment.yaml"
```

### 4. Removert 更新地图并运行 BA

```bash
/usr/bin/python3 tools/session_map.py update \
  --alignment "$RUN/aligned/alignment.yaml" --output "$RUN/updated"

/usr/bin/python3 tools/session_map.py ba \
  --update "$RUN/updated/update.yaml" --method hba --output "$RUN/ba"
```

`update` 输出 `updated_map.pcd`、变化结果与 `stable_frames/`。用 `--params-file` 指定 Removert 自己的 ROS YAML 以调整视场、采样间隔和稳定点距离；有多个查询会话时用 `--query` 选择一条。两会话各自的原始观测经稳定性筛选后进入 BA。旧累积子图可用于对齐，但不能恢复各次真实扫描的视线，做变化检测优先使用 RPGO 新录制的单扫描关键帧。

BA 可选 `--method balm2`，BALM2 帧数较多时可用 `--stride` 控制规模。HBA 默认两层，至少需要 51 个参与优化的稳定帧。流程将 BA 修正传播到未参与优化的帧，再用优化位姿重跑 Removert，输出 `ba/poses/` 与 `ba/final_map.pcd`。首次更新结果仍保留在 `updated/`。

## 1. UrbanNav：SuperLIO + SOLiD 在线回环

示例数据：`/home/ros/dataset/urbannav/2020-03-14-16-45-35`，输入话题为 `/velodyne_points`、`/imu/data`。

终端 1，启动前端：

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/vlp32.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2，启动 SOLiD。`urbannav` 配置已安装到 `solid_ros`；单会话闭环为开启状态：

```bash
ros2 launch solid_ros solid.launch.py \
  config:=urbannav \
  cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom \
  save_dir:="$OUT/urbannav_$(date +%Y%m%d_%H%M%S)" \
  use_sim_time:=true rviz:=true
```

确认日志为 `loop closing on` 后，在终端 3 播放：

```bash
ros2 bag play /home/ros/dataset/urbannav/2020-03-14-16-45-35 \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

只做前端建图时省略终端 2，并在终端 1 设置 `rviz:=true`。使用自适应降采样时，在通用 LIO launch 中加 `downsample_mode:=adaptive`。

播放结束后等待队列处理完成，先 Ctrl-C 停止 SOLiD，确认 `saved ... keyframes`，再停止 SuperLIO。关闭过程会补齐 session 位姿图与轨迹；强制杀进程可能留下不完整 session。`loops.csv` 保存检索候选，不能将其中的数量直接当作通过几何验证的回环数。

## 2. Unitree：分别录制两个无单会话回环的 session

输入数据为 `/home/ros/dataset/unitree/firstpart` 和 `secondpart`，话题为 `/unilidar/cloud`、`/unilidar/imu`。前端使用专用 `unitree_l1.yaml`；该文件中的外参是现有配置值，应与实际传感器一致。

对 **firstpart** 执行：

终端 1：

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/unitree_l1.yaml" \
  use_sim_time:=true rviz:=true
```

终端 2：

```bash
ros2 launch solid_ros solid.launch.py \
  config:=unitree_l1_no_loop \
  cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom \
  save_dir:="$OUT/unitree_solid/firstpart" \
  use_sim_time:=true rviz:=false
```

确认 `loop closing off`，然后在终端 3 播放：

```bash
ros2 bag play /home/ros/dataset/unitree/firstpart \
  --clock --rate 1.5 --topics /unilidar/cloud /unilidar/imu
```

结束后等待处理完成，正常停止 SOLiD 保存 session，再停止前端。对 **secondpart** 重新启动上述终端 1；终端 2、3 改用：

```bash
# 终端 2
ros2 launch solid_ros solid.launch.py \
  config:=unitree_l1_no_loop \
  cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom \
  save_dir:="$OUT/unitree_solid/secondpart" \
  use_sim_time:=true rviz:=false
```

```bash
# 终端 3
ros2 bag play /home/ros/dataset/unitree/secondpart \
  --clock --rate 1.5 --topics /unilidar/cloud /unilidar/imu
```

`unitree_l1_no_loop` 的 `loop_closing.enable: false` 关闭的是录制时的 GICP/iSAM2 单会话闭环，仍会生成描述子和 session。之后的跨会话联合优化独立运行。需要单会话回环时可使用 `config:=unitree_l1`，并保存到另一个新目录。

这两段 session 同时含有 `SCDs/`，也可直接作为 LT-SLAM 输入，见 [LT-Mapper 指南](lt_mapper_lifelong.md)。如果主要目标是 Removert 变化检测，建议从该 profile 复制一个新配置并将 `submap.scans` 设为 `1`；现有 `10` 扫描累积配置适用于描述子与配准，但累积子图内的点并非都来自当前帧传感器位置，会影响基于视线的动态清理。

## 3. SOLiD session 与多会话对齐

每段 session 的主要文件：

```text
firstpart/
├── Scans/000000.pcd ...          当前关键帧传感器坐标系点云，XYZI
├── SOLiDs/000000.txt ...         R-SOLiD / A-SOLiD
├── SCDs/000000.scd ...           兼容用 Scan Context
├── singlesession_posegraph.g2o
├── times.txt
├── keyframes.txt                原始 TUM 位姿
├── odom_poses.txt                原始 KITTI 位姿
├── loops.csv                    检索候选
└── optimized_poses.txt           仅单会话闭环开启时生成
```

若使用多帧累积，`Scans/` 保存的是累积子图在当前关键帧传感器系中的点云。关闭单会话闭环时，位姿图只有相邻里程计边，没有 `optimized_poses.txt`。

停止录制节点后，在新终端执行：

```bash
ros2 launch solid_multi_session align.launch.py \
  sessions:="$OUT/unitree_solid/firstpart $OUT/unitree_solid/secondpart" \
  save_dir:="$OUT/unitree_solid/aligned" rviz:=true
```

第一个 session 是参考。流程为 R-SOLiD 检索 → A-SOLiD 偏航初值 → GICP → 会话变换共识 → 关键帧联合 LM 优化。当前其他会话分别直接匹配参考会话，因此都需要与首个会话有重叠。

检查 `ALIGNED`、内点数以及 RViz 几何对齐。当前默认共识门限为平移差 3 m、旋转差 5°、至少 3 个内点，具体见 `src/Descriptor/SOLID/tools/multi-session-slam/config/lidar.yaml`。这些门限不是精度保证。

输出为 `<session>_aligned.txt`、`<session>_aligned_tum.txt` 和 `inter_session_loops.csv`。合并点云发布到 `/solid_ms/map`，轨迹和约束位于 `/solid_ms/paths`、`/solid_ms/loops`。当前保存入口不会自动写 `merged.pcd`，也不会清理动态物体或已消失的旧物体。

该节点离线处理保存的数据，不需要重放 bag。处理完成后保留 RViz 发布，查看结束可正常 Ctrl-C。LT-SLAM 是使用同一批原始 session 的另一条对齐路线，不需要先运行本节的 SOLiD 对齐；比较时请使用独立输出目录。

## 4. RPGO 回环与优化地图保存

### SE(3)-LIO + RPGO：UrbanNav

本工作区提供 `rpgo/se3_lio.launch.py` 组合入口，默认使用
`se3_lio/config/urbannav.yaml`、室外 VGICP/CPU 配准和 Kimera PCM3D。
UrbanNav 目录下有多段数据，下面选择完整的 `2020-03-14-16-45-35`（约 301 秒）。

首次或修改源码后编译（新终端）：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
MAKEFLAGS=-j1 colcon build --executor sequential --packages-select se3_lio rpgo
source install/setup.bash
```

SE(3)-LIO 的 C++ ROS 2 节点在本工作区默认按 `LIDAR_TYPE=velodyne` 编译，
可读取 UrbanNav 不带逐点时间的 32 线点云；按方位角和 10 Hz 转速近似逐点时间，
沿用现有 `urbannav.yaml` 外参。此近似和外参尚未通过真值精度评估。
旧构建若缓存了其他雷达类型，用
`MAKEFLAGS=-j1 colcon build --cmake-clean-cache --executor sequential --packages-select se3_lio`
清理该包的 CMake 缓存并按新默认重建；工作区已有的 GTSAM/RPATH 默认设置会继续生效。
核心和 Python 目录的 `COLCON_IGNORE` 只阻止 colcon 重复发现独立 CMake 工程；
ROS 包仍通过 `add_subdirectory` 构建核心。

终端 1，一次启动前端、RPGO 和专用 RViz：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.bash
OUT="$PWD/maps/se3_lio_urbannav_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
ros2 launch rpgo se3_lio.launch.py \
  use_sim_time:=true rviz:=true \
  save_map_path:="$OUT/optimized_map.pcd"
```

终端 2，看到 `Loop backend ready` 后播放：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.bash
ros2 bag play /home/ros/dataset/urbannav/2020-03-14-16-45-35 \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

默认 0.5 倍速播放约需 10 分钟；无图形界面时用 `rviz:=false`。
不要同时启动其他 LIO 或回环后端。播放结束后等待处理完成，
在终端 1 按 Ctrl-C 正常关闭，RPGO 自动将全部保留关键帧按最终图位姿保存为
`$OUT/optimized_map.pcd`（0.2 m 体素）。也可在节点仍运行时手动保存：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

接口为 `/local/odometry` + `/local/cloud_registered_body`，点云已在 IMU/body 系，
RPGO 使用 `cloud_coordinates=body`，不会重复施加雷达到 IMU 的外参。
初始化未完成的扫描不发往后端；有效点云和里程计使用相同的扫描末端参考时间。
TF 为 `map → world → base_link`：前端发布 `world → base_link`，
后端发布 `map → world`。RViz 显示原始轨迹、优化轨迹、当前点云、优化地图和已选回环。
地图发布话题为 `/lio_slam/map`，优化轨迹为 `/lio_slam/path`。

可用真实数据短段检查接口、时间戳、TF、关键帧和 PCD 保存：

```bash
python3 src/RPGO/ros2/test/se3_lio_urbannav_smoke.py \
  --seconds 20 --rate 0.5
```

该检查默认使用独立 ROS domain 176，不启动 RViz；临时结果目录会在终端打印。
短段接口检查不等同于完整序列回环率或轨迹精度评估。

### SuperLIO + RPGO

这是与 SOLiD 并列的后端路线。先按第 1 节启动 SuperLIO，在播放数据前另启 RPGO：

```bash
ros2 launch rpgo rpgo.launch.py \
  use_sim_time:=true \
  registration_config:="$PWD/src/RPGO/config/loop_outdoor_gicp.yaml" \
  save_map_path:="$OUT/reference_map.pcd" \
  save_map_voxel_size:=0.2 save_map_on_shutdown:=true
```

默认输入 `/lio/cloud_world`、`/lio/odom`。RPGO 独立选择关键帧，默认执行 Scan Context → fast_gicp → Kimera PCM3D → LM（`graph_solver:=isam2` 可切回原后端），发布 `map → world`。支持其他 LIO 的标准点云与里程计输入，坐标系、同步与设备配置见 [RPGO README](../src/RPGO/README.md)。

RPGO 用相邻原始 LIO 位姿的相对增量建立里程计边，新节点初值为“上一节点优化位姿 × 原始运动增量”。回环后保留原始里程计，用最新图节点更新 `T_map_odom = X_latest * inverse(O_latest)`，后续节点继续接入优化轨迹；不向 SuperLIO 的 ESKF 回写校正。`/lio_slam/odom` 按关键帧入图或回环图更新发布，高频地图系位姿可由 `map → world → imu` 的 TF 链获得。详细公式见 [前端位姿如何接入优化图](../src/RPGO/README.md#前端位姿如何接入优化图)。

默认 CPU GICP；启动时可选 `registration_algorithm:=vgicp registration_device:=cpu`。CUDA 编译条件齐全时可选 `registration_algorithm:=vgicp registration_device:=cuda`；`RPGO_WITH_CUDA=AUTO` 在缺少编译环境时回退 CPU 构建，运行默认仍为 CPU。

停止输入、等待接收完成后调用：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

服务等待配准队列结束，以最新优化位姿保存所有保留关键帧，显示帧数限制不截断保存地图。配置后正常退出也可自动保存。纯前端保存地图则使用传感器 YAML 中的 `lio.map.save_map`、`save_map_dir`、`map_name`，保存结果未经过回环校正。

## 5. 将 SOLiD 合并结果用于 HBA / BALM2

以下例子接续第 2、3 节，在已有 `firstpart`、`secondpart` 及其 `aligned` 目录上转换，不重放 bag。点云保持局部坐标，位姿取对应的多会话对齐结果。两种优化使用相同初值，避免 HBA 运行后覆盖初值再影响比较。

### 准备 BA 输入

使用 `tools/solid2ba.py` 转换。脚本校验帧数、时间戳和四元数，复制局部点云，保存帧对应关系，并拒绝覆盖已有输出目录：

```bash
/usr/bin/python3 tools/solid2ba.py \
  --input "$OUT/unitree_solid" \
  --output "$OUT/unitree_solid/ba_input" \
  --sessions firstpart secondpart \
  --order timestamp
```

`--input` 是包含各 session 子目录的根目录，默认从其 `aligned/` 读取 `<session>_aligned_tum.txt`；轨迹位于其他目录时使用 `--aligned-dir /path/to/aligned`。省略 `--sessions` 时自动识别全部对齐轨迹。`--format hba` 或 `--format balm2` 可仅导出一种格式，默认同时导出。

脚本默认按 session 顺序拼接。此例的两个 Unitree bag 来自同一次录制且时间重叠，显式使用 `--order timestamp` 按时间交错排列；不同日期或时钟的会话请保留默认顺序，并检查拼接边界的空间连续性。

HBA 输入：`ba_input/hba/pcd/000000.pcd ...` 和 `pose.json`，位姿格式为 `tx ty tz qw qx qy qz`，不是 JSON 语法。BALM2 输入：`ba_input/balm/datas/benchmark_realworld/full0.pcd ...` 和 `alidarPose.csv`，每个位姿为四行逗号分隔的矩阵。

多帧累积子图及同源 bag 的重叠时段可能重复使用原始观测。上述转换保留所有关键帧，未做观测去重；评价几何改善时应考虑这一点。

### HBA 分层优化

```bash
ros2 launch hba hba.launch.py \
  data_path:="$OUT/unitree_solid/ba_input/hba" \
  pcd_name_fill_num:=6 total_layer_num:=3 thread_num:=4
```

HBA 原地更新 `pose.json`，初值保留在 `pose_initial.json`。每层至少需要 10 个位姿，帧数不足时减少层数。它不自动输出完整合并 PCD。优化后查看：

```bash
ros2 launch hba visualize.launch.py \
  file_path:="$OUT/unitree_solid/ba_input/hba" \
  pcd_name_fill_num:=6 rviz:=true
```

### BALM2 平面 BA

```bash
ros2 launch balm2 benchmark_realworld.launch.py \
  file_path:="$OUT/unitree_solid/ba_input/balm" \
  voxel_size:=2.0 rviz:=true interactive:=false keep_alive:=true
```

`file_path` 必须是包含 `datas/` 的目录。当前真实数据入口将全部关键帧作为一个窗口优化，初始显示会归一到首帧坐标系；固定坐标系为 `camera_init`。优化后发布点云，尚未自动保存优化位姿或完整 PCD；`keep_alive:=true` 使节点保留供 RViz 查看。

BALM2 的 Hessian 临时矩阵泄漏已修复，但大窗口仍有较高内存开销。退出码 `-9` 应结合内核 OOM 日志确认；`Insufficient planes` 则说明平面关联不足，本次优化失败。比较优化前后的墙面厚度、接缝和轨迹，不要仅凭残差下降认定全局地图正确。

## 6. GLIM 多会话合并（可选）

GLIM 当前位于 `src/Lifelong/glim`，由 `COLCON_IGNORE` 排除，未包含在默认 10 包编译验证中。它需要兼容的 `gtsam_points`、Iridescence（Viewer）、Boost、OpenCV 等依赖，并与工作区使用相同的 GTSAM ABI。

当前根目录 `tools/lio2glim.py` 的源码定位仍使用旧 `src/glim` 路径，所以下面的 dump 转换命令属于可选路线，需先适配该定位逻辑后再执行。当前直接可用的会话合并流程见第 3、8 节。算法与 Viewer 操作见 [GLIM 合并说明](../src/Lifelong/glim/docs/mapping_merge_pipeline.md)。

启用并构建：

```bash
mv src/Lifelong/glim/COLCON_IGNORE src/Lifelong/glim/COLCON_IGNORE.disabled
colcon build --executor sequential --packages-select glim
source install/setup.sh
```

恢复默认排除状态时，将标记移回：`mv src/Lifelong/glim/COLCON_IGNORE.disabled src/Lifelong/glim/COLCON_IGNORE`。GLIM ROS 2 接口已合并到 `glim` 包，入口是 `ros2 run glim offline_viewer`，不是 `glim_ros`。

每个会话独立运行 SuperLIO 和 RPGO，在播放前另开终端录制：

```bash
# 第一段录制；第二段使用新的 secondpart_result 目录并重启算法
ros2 bag record -o "$OUT/firstpart_result" /lio_slam/keyframe /lio_slam/path
```

停止播放后等待后端处理完成，停止录制，再停止算法。关键帧类型是 `rpgo/msg/KeyFrame`；旧 bag 使用 `super_lio_slam/msg/KeyFrame` 时还需相应旧接口，导出器按元数据选择消息类型。

导出并转换两个会话：

```bash
for part in firstpart secondpart; do
  python3 tools/export_superlio.py \
    --bag "$OUT/${part}_result" --out "$OUT/${part}_export"
  python3 tools/lio2glim.py \
    --poses "$OUT/${part}_export/poses.txt" \
    --clouds "$OUT/${part}_export/clouds" \
    --out "$OUT/${part}_dump" --frames-per-submap 10 \
    --voxel-size 0.2 --config src/Lifelong/glim/config
done
ros2 run glim offline_viewer "$OUT/firstpart_dump"
```

在 Viewer 加载另一会话，选择重叠区域，以人工初值或 FPFH 全局配准得到粗对齐，再精配准、创建跨会话约束、查找重叠子图并优化。确认几何结果后，将合并 dump 保存为 `$OUT/merged_dump`，然后导出：

```bash
python3 tools/glim2lio.py \
  --dump "$OUT/merged_dump" --out "$OUT/merged_export" \
  --global-cloud --global-voxel-size 0.2
```

结果点云为 `$OUT/merged_export/merged.pcd`。GLIM 全局优化以子图位姿为主，可使用点云几何匹配代价因子；外部转换得到的子图不会自动补做原生 GLIM 的子图内 BA。单独一张 PCD 不含继续合并所需的完整图结构；保留 dump。

## 7. 参考地图重定位

停止当前建图和回环节点，用已保存的参考 PCD 启动重定位：

```bash
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/vlp32.yaml" \
  map_path:="$OUT/reference_map.pcd" use_sim_time:=true rviz:=true
```

参考图也可以是 GLIM 导出的 `merged.pcd`。另一个终端按第 1 节回放 UrbanNav。先短暂静止完成 IMU 初始化；局部累积地图通过 FPFH/TEASER++/GICP 验收后，转换最新状态和协方差，再跟踪参考地图，默认不修改参考图。

```bash
ros2 topic echo /lio/relocation/status \
  --qos-durability transient_local --qos-reliability reliable
```

状态为 `WAITING_FOR_STATIONARY_IMU → LOCAL_TRACKING → WORLD_MAP_TRACKING`。配置、先验与 `/initialpose` 用法见 [SuperLIO README](../src/Location/SuperLIO/README.md)，理论见 [重定位数学说明](relocation_math.md)。

## 8. LT-Mapper：锚点对齐与地图更新

第 2 节录制的 `firstpart`、`secondpart` 可以直接交给 LT-SLAM；它读取 `Scans/`、`SCDs/` 和 `singlesession_posegraph.g2o`，不读取 `SOLiDs/`。当前实现只接受一个 central/query 会话对。

完整可复制步骤见 [LT-Mapper 使用指南](lt_mapper_lifelong.md)：先为本次运行生成独立的 `ltslam.yaml`，设置 session 根目录、两个会话名称和新输出目录，再执行：

```bash
ros2 launch ltslam run.launch.py params_file:="$RUN/ltslam.yaml"
```

此处 `$RUN` 由该指南中的准备步骤创建，不是录制目录。看到 `Processing complete` 后，可直接查看已保存的对齐结果，不需要重新优化：

```bash
/usr/bin/python3 tools/view_ltmapper.py --config "$RUN/ltslam.yaml"
```

查看器依赖 NumPy、PyYAML、Open3D 和桌面显示环境。青色为 central，橙色为 query，RGB 坐标轴标记各会话起终点姿态。当前 LT-SLAM 不发布对齐地图，附带 RViz 配置订阅的是 Removert 话题，不能直接显示这一步结果。

检查重叠区域是否对齐，正常 Ctrl-C 结束 LT-SLAM，并按指南生成 `removert.yaml` 后继续：

```bash
ros2 launch removert run_ltmapper.launch.py params_file:="$RUN/removert.yaml"
```

`removert.yaml` 必须指向原 session 的 `Scans/` 和同一套对齐后的 KITTI 位姿。Removert 完成后输出 `$RUN/updated/updated_map.pcd`、`updated_map_strong.pcd` 及更新/变化扫描。默认包内配置的 `/data/ltmapper/...` 是示例路径，需要替换；不能直接使用 TUM 八列轨迹代替 KITTI 12 列位姿。

## 9. 独立查看 Scan Context

只测试描述子时，无需启动回环或图优化：

```bash
ros2 launch scancontext_ros2 scancontext_extract.launch.py \
  input_topic:=/unilidar/cloud \
  output_dir:="$OUT/sc_$(date +%Y%m%d_%H%M%S)"
```

在其他终端发布点云或播放包含该话题的 bag。节点逐帧保存 SC CSV，并发布 `/scancontext/image`；需要 RViz 时使用同包的 `visualize_descriptors.launch.py` 和相同参数。该提取器不生成多会话所需的完整 session；录制 session 仍使用第 2 节的 `solid_ros`。

## 旧版命令迁移

- 源码按 `src/Location`、`src/Descriptor`、`src/Lifelong`、`src/BA` 分类；RPGO 位于 `src/RPGO`，SOLiD 位于 `src/Descriptor/SOLID`。colcon 从 `src/` 自动发现，无需手写嵌套 `--base-paths`。从旧布局迁移后首次构建加 `--cmake-clean-cache`，ROS 包名和 launch 命令不变。
- 已删除 SOLiD 可选里程计子模块、集成 `run.launch.py` 和平台 launch。直接使用 `solid_ros solid.launch.py` 订阅 SuperLIO 输出；唯一内置第三方源码为 `nanoflann.hpp`。
- `super_lio_slam slam.launch.py`、`loop_backend.launch.py` 已迁出。RPGO 使用 `rpgo.launch.py` 或其 `superlio.launch.py` 组合入口；前端传感器 launch 不再自动启动回环。
- 前端旧的 `enable_loop_backend`、`publish_keyframes`、`slam_config` 不再使用，RPGO 使用 `backend_config`。GLIM 接口属于 `glim`，不再单独构建 `glim_ros`。
- 无需旧的 `solid_env.bash` 或手工切换 GTSAM 库路径。发生符号错误时核对编译配置与实际加载库，不要混用不同 GTSAM ABI。
