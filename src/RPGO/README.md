# RPGO（slim，SOLiD-only）

RPGO 是独立的回环与位姿图优化后端。它接收 Super-LIO、KISS-ICP 或自定义 LIO 的连续位姿和去畸变点云，使用 SOLiD 描述子检索回环候选，经 KISS-Matcher / GICP 验证后，由 PCM3D + iSAM2 或 Huber + iSAM2 优化，并可将结果录制成 Session。

本分支不再编译 Scan Context，也不保留 `descriptor=sc` 选项或 `sc_*` 参数。`descriptor` 只接受 `solid`，Session 只写 `SOLiDs/`。

## 模块

```text
src/RPGO/
├── include/rpgo/、src/core/   后端、SOLiD 检索、配准、PGO、SessionRecorder
├── ros2/                      ROS 2 节点、launch、消息与 RViz 配置
├── config/                    backend / descriptor / registration / adapter YAML
├── tools/                     rpgo_session_recheck 与离线 Session 实现
├── test/                      原生回环、PCM、配准和 Session 测试
└── examples/                  无 ROS 的 C++ 消费示例
```

`librpgo.so` 直接编译 `src/Descriptor/SOLID/cpp/src/extractor.cpp`；同时依赖 `thirdparty/small_gicp` 和可选的 `thirdparty/kiss-matcher-simplify`。CMake 会检查 SOLiD 源码是否存在。

## 处理流程

1. 输入适配：检查位姿/点云帧名，按扫描时间同步或插值里程计，得到机体系去畸变点云与位姿。
2. 关键帧和里程计边：按位移、转角或时间间隔选关键帧；相邻原始位姿构成里程计约束。
3. SOLiD 检索：R-SOLiD 做候选初筛，A-SOLiD 算相似度与偏航初值。
4. 子图配准：可选 KISS-Matcher 粗配准，再用 small_gicp 的 GICP / GICP-ST / VGICP 精配准并做覆盖率、残差和退化验收。
5. 图优化：默认 `kimera_pcm` 用 PCM3D 选一致回环后交 iSAM2；`isam2` 模式用 Huber 核。
6. 输出：发布 `map→odom`、优化轨迹/地图和诊断；可选写出 `Scans/`、`SOLiDs/`、g2o、位姿与地图。

## 构建

```bash
source /opt/ros/humble/setup.bash
cd /home/ros/rosws/LIO-SLAM-ROS2
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select rpgo
source install/setup.bash
```

默认构建 `rpgo_backend_node`、`rpgo_session_recheck` 和 Python 扩展 `_rpgo_offline`。可关闭的选项仍为 `RPGO_WITH_KISS_MATCHER`、`RPGO_BUILD_SESSION_RECHECK`、`RPGO_BUILD_OFFLINE_PYTHON`。

## 与 Super-LIO 联用（Unitree 示例）

终端 1：

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/unitree_l1.yaml" \
  use_sim_time:=true rviz:=false
```

终端 2（先准备好一个新 Session 目录）：

```bash
CFG="$PWD/src/RPGO/config"
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$CFG/backend/indoor.yaml" \
  registration_config:="$CFG/registration/indoor.yaml" \
  adapter_config:="$CFG/adapter/superlio_unitree.yaml" \
  descriptor_config:="$CFG/descriptor/solid_unitree.yaml" \
  session_dir:="$PWD/maps/unitree_session" \
  use_sim_time:=true rviz:=true rviz_config:="$PWD/src/RPGO/ros2/rviz/superlio.rviz"
```

随后回放包含 `/unilidar/cloud` 和 `/unilidar/imu` 的 bag，并加 `--clock`。其他传感器的外参、视场和量程必须与 adapter / descriptor 配置一致。KISS-ICP 或其他 LIO 可通过 `adapter/default.yaml` 和选题话题接入；输入约定是连续、未经 RPGO 修正的 `nav_msgs/Odometry` 与已完成去畸变的 `PointCloud2`。

### 配置目录

- `config/backend/`：关键帧、回环候选门限、PCM/图噪声、地图输出等；`slam.yaml` 为通用默认。
- `config/descriptor/`：SOLiD 的 range/angle/height 分箱、FOV、量程、体素、相似度门槛和候选数。
- `config/registration/`：GICP 参数、KISS-Matcher 粗配准门限和覆盖率/残差验收。
- `config/adapter/`：Super-LIO 的 Unitree、UrbanNav、MCD、R3LIVE、LiLOC 适配；`nclt.yaml` 仅保留给离线补检的 NCLT 标定；`default.yaml` 是通用模板。

`descriptor` 必须为 `solid`；不存在 `sc.yaml`、`sc_num_*`、`sc_distance_threshold` 或 `sc_candidate_count`。

## Session 输出

启用 `session_dir` 后，正常退出会写出：

```text
<session>/
├── Scans/000000.pcd ...       传感器局部坐标（去畸变）
├── SOLiDs/000000.txt ...      第 1 行 R-SOLiD，第 2 行 A-SOLiD
├── times.txt                  秒 + 小数
├── odom_poses.txt             前端原始位姿（KITTI 3×4）
├── optimized_poses.txt        图优化位姿
├── posegraph.g2o              顶点、里程计边和被选回环边
├── optimized_map.pcd
└── session.yaml               keyframes、SOLiD 几何、图求解器等
```

不再创建 `SCs/`、`SCDs/` 或 `session.yaml:scan_context`。旧 Session 若带 `SOLiDs/` 仍可用于离线补检；只有 Scan Context 的旧数据不再支持。

## 离线补检

```bash
ros2 run rpgo rpgo_session_recheck --help
ros2 run rpgo rpgo_session_recheck \
  --session /path/to/session --output /path/to/new_result \
  --config-root "$PWD/src/RPGO/config" --query-begin 100 --query-end 120 --save-map
```

离线配置根目录使用 `backend/nclt.yaml`、`registration/nclt.yaml`、`descriptor/nclt.yaml` 和 `adapter/nclt.yaml` 作为模板，之后可用结果目录中的配置继续调参。补检通过 SOLiD 缓存匹配历史帧，接受的回环进入同一套配准/PCM/PGO，不会改写源 Session。

交互式补检：

```bash
python3 tools/rpgo_offline_gui.py
```

GUI 只识别 `SOLiDs/`，不再显示 SC 参数或描述子切换项。工具说明见 [tools/README.md](../../tools/README.md)。

## 测试

```bash
ctest --test-dir build/rpgo --output-on-failure
```

原生测试覆盖注册日志、PCM3D、回环后端、里程计协方差、SOLiD Session 导出与传感器系、地图写出、子图配准和 KISS-Matcher 联动。
