# RPGO

独立的松耦合回环与位姿图优化库。核心依赖 Eigen、PCL、fast_gicp、Scan Context、SOLiD 和 GTSAM；PCM 与求解器源码已由 Kimera-RPGO 移植并内置；不依赖 ROS、SuperLIO、IMU 状态或前端内部地图。ROS 2 适配层是同名的独立 `rpgo` 包。

工作区路径为 `src/RPGO`。可直接运行的 SuperLIO / SE3LIO 启动、bag 播放与地图保存步骤见 [Quickstart 在线回环示例](../../docs/quickstart.md#三urbannav-在线回环与地图保存)。通过 `descriptor: sc | solid` 切换检索，通过 `session_dir` 启用 Session 录制。录制目录在正常退出时完成，可直接用于两种离线对齐。见 [四阶段流程](../../docs/quickstart.md#二unitree-四阶段流程)。

## 目录与职责

```text
RPGO/
  include/rpgo/core/              通用 API、图适配器与求解器头文件
  include/rpgo/outlier/           PCM 与外点筛选接口
  include/rpgo/max_clique_finder/ 最大团搜索头文件
  include/rpgo/utils/             几何、图与日志工具头文件
  src/core/                      后端、配准、地图、图适配器及求解器
  src/max_clique_finder/          最大团搜索实现
  src/utils/                     日志和图工具实现
  licenses/                      移植代码的许可、版权及来源说明
  ros2/include/      ROS 节点头文件
  ros2/src/          标准话题/关键帧输入、时间同步、TF、可视化、保存服务
  ros2/msg/          RPGO 自己的 KeyFrame 消息
  ros2/launch/       RPGO 独立启动入口
  config/            后端、室内/室外配准与适配参数
  test/              无 ROS 的集成测试
  examples/          独立 find_package(rpgo) 外部 LIO 消费示例
```

源码位于 `src/RPGO`。工作区从 `src/` 自动发现该包，无需额外的嵌套 `base-paths`。Scan Context 源码位于 `src/Descriptor/SC`，fast_gicp 位于 `src/Location/SuperLIO/third_party/fast_gicp`；CMake 默认路径与此布局一致，也可通过缓存参数覆盖。

## 算法与设备

| registration_algorithm | CPU | CUDA/GPU |
|---|---|---|
| gicp | FastGICP，默认 | 不支持 |
| gicp_st | FastGICPSingleThread | 不支持 |
| vgicp | FastVGICP | FastVGICPCuda |
| ndt | 不支持 | NDTCuda |

`registration_device` 默认 `cpu`，GPU 使用 `cuda` 或别名 `gpu`。`registration_num_threads` 控制 CPU 并行度；`registration_voxel_resolution_m` 控制 VGICP/NDT 内部体素，与点云预降采样大小独立。所有后端共用覆盖率、MSE、修正幅度和几何退化检查。

编译参数 `RPGO_WITH_CUDA=AUTO` 默认自动检测 **Linux nvcc、CUDA toolkit 和 nvbio**。缺少编译环境时正常生成 CPU 版本；`OFF` 强制 CPU 版本，`ON` 要求 CUDA 条件齐全，否则明确报错。是否启用编译不取决于构建机器当前是否接有 GPU，运行时仍默认 CPU。GPU 模式启动时通过 CUDA runtime 查询设备；未编入 CUDA、没有可用 GPU 或组合不受支持时明确拒绝，不静默更换算法。

启动日志显示 CPU 线程数、CUDA 编译状态、可用 GPU 数和实际算法/设备。本项目使用 fast_gicp 上游源码，不修改供应商算法。

## 构建

工作区已安装 GTSAM 和 PCL 的情况下，在工作区根目录执行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
git submodule update --init --recursive -- src/Location/SuperLIO/third_party/fast_gicp
colcon build --executor sequential --packages-select rpgo
source "$WS_DIR/install/setup.bash"
```

只重新编译后端：`colcon build --executor sequential --packages-select rpgo`。根目录的 `colcon_defaults.yaml` 自动发现嵌套包并统一 GTSAM 路径，无需单独编译 Kimera 或手工设置库搜索路径。只构建 RPGO 不需要 Livox 或 TEASER++。

PCM、求解器和最大团源码已整合到 RPGO，统一编译进 `librpgo.so`，不再生成或链接 `librpgo_kimera.so`，也不使用 `RPGO_KIMERA_DIR`。原 `third_party/Kimera-RPGO/` 暂时保留，作为上游参考，不参与构建，删除与否由用户决定。

移植来源、原始提交、许可证和文件映射见 [licenses/README.md](licenses/README.md)。内部求解器命名空间统一为 `rpgo::detail`，最大团模块为 `rpgo::detail::FMC`；对外接口仍为 `rpgo::Backend` 等。统一使用 `rpgo/core/Backend.hpp`、`rpgo/core/Registration.hpp`、`rpgo/core/MapWriter.hpp`，所有转发头文件已移除，工作区内调用及示例均使用实际定义所在的路径。PCM 为头文件模板实现，位于 `include/rpgo/outlier/`。

GPU 构建依赖缺失时，可在 fast_gicp 仓库中执行 `git submodule update --init thirdparty/nvbio`。CUDA toolkit 与宿主编译器应互相兼容；架构可用 `-DCMAKE_CUDA_ARCHITECTURES=89` 显式指定。WSL 使用 Linux CUDA toolkit，而不是 Windows PATH 中的 nvcc.exe。

纯 C++ 构建与安装（无需 source ROS）：

```bash
cmake -S src/RPGO -B build/rpgo_standalone \
  -DCMAKE_BUILD_TYPE=Release -DRPGO_BUILD_ROS2=OFF -DRPGO_WITH_CUDA=AUTO \
  -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM
cmake --build build/rpgo_standalone --parallel 2
ctest --test-dir build/rpgo_standalone --output-on-failure
cmake --install build/rpgo_standalone --prefix "$PWD/install/rpgo_standalone"
cmake -S src/RPGO/examples -B build/rpgo_consumer \
  -DCMAKE_PREFIX_PATH="$PWD/install/rpgo_standalone"
cmake --build build/rpgo_consumer --parallel 2
```

## Kimera PCM 回环筛选

RPGO 仅保留三维位姿路径：`gtsam::Pose3` / `SE(3)`，包含 XYZ 和 roll/pitch/yaw 六自由度。保留 `PCM3D` 和 `PcmSimple3D`，在线后端默认使用前者；二维 PCM 参数、类型、求解分支和二维 G2O 导出代码已移除。PCM 模板显式限制为 `Pose3`。Scan Context 的极坐标矩阵仍用于描述三维点云。

默认处理链为（PCM 源码内置于 RPGO）：

```text
连续 LIO → Scan Context 候选 → fast_gicp 几何验证
        → Kimera PCM3D 一致性图与团选择 → LM 优化 → 校正轨迹 / 地图
```

此版本 Kimera 使用启发式最大团搜索，不保证求得数学上的全局最大团。PCM 的外点是回环约束，不是点云中的动态物体；它不能自动删除行人、车辆或过期地图点。

ROS 参数（也可直接通过 `rpgo.launch.py` 同名参数覆盖）：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `graph_solver` | `kimera_pcm` | PCM3D + LM；`isam2` 恢复原 Huber + iSAM2 后端 |
| `pcm_odom_threshold` | `-1.0` | 与原始里程计的一致性 Mahalanobis 距离门限；负数关闭此检查，避免直接否定累积漂移较大的真回环 |
| `pcm_lc_threshold` | `5.0` | 回环两两一致性的 Mahalanobis 距离门限，必须为正，不是米或弧度 |

两项门限均受里程计/回环协方差影响，`graph_*_sigma` 仍需按数据设置。PCM 模式使用高斯回环噪声计算一致性，`graph_loop_huber_k` 仅在 `isam2` 模式使用，当前未启用 GNC。

```bash
ros2 launch rpgo rpgo.launch.py graph_solver:=kimera_pcm pcm_lc_threshold:=5.0
# 使用原后端进行对比：
ros2 launch rpgo rpgo.launch.py graph_solver:=isam2
```

GICP 的绿色 `Accept` 表示通过几何验收；`Loop ... Accept` 且 `Stage=GraphSelected` 表示当前被图优化器选中，红色 `Loop ... Rejected` 且 `Stage=PCMNotSelected` 表示当前未被 PCM 选中。一条孤立错误回环在没有其他证据时仍可能入选，PCM 不保证首次回环正确。新回环到来后可能重新选择一致集合；`Snapshot.loops` 和 RViz 回环线均表示当前集合，轨迹、地图和 `map_from_odom` 同步更新。

GICP 日志使用 ANSI 局部颜色和首字母大写的字段名：`Initial`、`MSE`、`Overlap`、`CurrentOverlap`、`Inliers`、`InfoRatio`、`FineMs`、`Stage`、`Algorithm`、`Device`。`Rejected` 和未达到门限的已计算指标标红；通过验收时 `Accept`、`Overlap` 和 `CurrentOverlap` 标绿。数值旁附比较符及门限，与代码的严格/非严格边界一致。尚未计算的指标显示 `N/A`；例如覆盖率检查提前拒绝时，不能把信息矩阵尚未计算的比值当作零值退化。点数不足时额外输出 `SourcePoints` / `TargetPoints` / `CurrentPoints`，修正量过大时额外输出 `RefinementTranslation` / `RefinementRotation`。通过 `tee` 保存的原始日志会保留颜色转义序列，程序解析前可先剥离 ANSI 控制码。

为保持里程计链与回环边可区分，后端仅检索非相邻历史节点。所有 Kimera 调用仍在后端图锁内串行执行；新增里程计节点只传播位姿，回环到来时批量 LM 优化，长序列应关注日志中的 `graph` 耗时。

## 连接 SuperLIO 或其他 LIO

先启动所选 LIO。SuperLIO 示例：

```bash
ros2 launch super_lio_slam vlp32.launch.py rviz:=true
# 另一个终端，仅启动独立 RPGO 后端，运行默认 CPU：
ros2 launch rpgo rpgo.launch.py
# CPU VGICP：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cpu
# CUDA VGICP（需编译及运行设备支持）：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cuda
```

SE(3)-LIO 使用 `ros2 launch se3_lio run.launch.py` 启动前端，在另一个终端用 `ros2 launch rpgo rpgo.launch.py` 启动后端。UrbanNav 分别用 `urbannav.yaml`、`se3_lio.yaml` adapter 和 `loop_outdoor_gicp.yaml` 配准配置，前后端均设置 `use_sim_time:=true`。TF 为 `map → world → base_link`，可通过 `save_map_on_shutdown:=true` 在退出时保存地图。
前端须按 `LIDAR_TYPE=velodyne` 构建。其 `/local/odometry` 和
`/local/cloud_registered_body` 采用相同扫描末端时间；点云已在 body 系，
`config/se3_lio.yaml` 采用 `cloud_coordinates=body`。
联用时在前端关闭 RViz，在 RPGO 中按数据集和前端选择 `adapter_config` 与 `rviz_config`。

| 数据集 | Super-LIO 适配器 | SE(3)-LIO 适配器 |
| --- | --- | --- |
| Unitree L1 | [superlio_unitree.yaml](config/superlio_unitree.yaml) | [se3_lio_unitree.yaml](config/se3_lio_unitree.yaml) |
| UrbanNav | [superlio_urbannav.yaml](config/superlio_urbannav.yaml) | [se3_lio.yaml](config/se3_lio.yaml) |

RViz 配置按前端选择。 [SE(3)-LIO RViz](ros2/rviz/se3_lio.rviz) · [Super-LIO RViz](ros2/rviz/superlio.rviz)

完整启动和播放命令见 Quickstart。 [Unitree](../../docs/quickstart.md#二unitree-四阶段流程) · [UrbanNav](../../docs/quickstart.md#三urbannav-在线回环与地图保存)

### 用自己的配置连接 LIO

将三个 YAML 指向实际文件。可以从 RPGO 安装目录的 `config/` 复制 `adapter.yaml`、`slam.yaml`，以及 `loop_indoor_gicp.yaml` 或 `loop_outdoor_gicp.yaml`。在 adapter 中填写话题、帧名和必要的外参。

```bash
ADAPTER_CONFIG="/path/to/lio_adapter.yaml"
LOOP_CONFIG="/path/to/slam.yaml"
REGISTRATION_CONFIG="/path/to/registration.yaml"
RUN_DIR="$(mktemp -d)"

ros2 launch rpgo rpgo.launch.py \
  adapter_config:="$ADAPTER_CONFIG" backend_config:="$LOOP_CONFIG" \
  registration_config:="$REGISTRATION_CONFIG" \
  session_dir:="$RUN_DIR/session" save_map_path:="$RUN_DIR/optimized_map.pcd" \
  save_map_on_shutdown:=true use_sim_time:=true
```

回放时在前端终端使用 `BAG_DIR` 变量，另一个终端执行 `ros2 bag play "$BAG_DIR" --clock`。实时运行时关闭仿真时间。处理顺序及录制格式见 [前端和回环实现](../../docs/1.lio_loop_rpgo.md)。

输入契约：

- `nav_msgs/Odometry` 为连续、未受 RPGO 校正反馈的 `T_odom_body`；header/child frame 必须与配置匹配。
- `PointCloud2` 已完成运动去畸变；时间戳对应这片点云采用的参考时刻。
- `cloud_coordinates=body`：点云已经在配置的机体系。
- `cloud_coordinates=odom`：点云在里程计世界系；适配层按同一时刻位姿逆变换回机体系。
- `cloud_coordinates=sensor`：点云在 sensor_frame_id；须在 adapter YAML 中设置真实的 `body_from_sensor=[x,y,z,roll,pitch,yaw]`，单位米/度。
- 相同时间直接使用位姿，否则用相邻里程计样本插值平移和四元数。两侧时间差须各自不超过 sync_tolerance_s；不外推。不接受时间倒退，重播/换会话时重启节点。
- 关键帧按位移、转角或时间间隔触发。回环后端无需前端提供专用消息。

若外部程序已有关键帧，也可使用 `input_mode:=keyframes`，发布 `rpgo/msg/KeyFrame` 到 `/rpgo/keyframe_input`，或直接调用 C++ API。

C++ 接口：

```cpp
rpgo::Backend backend(settings, callbacks);
rpgo::Keyframe frame;
frame.id = external_id;
frame.stamp_ns = sensor_time_ns;
frame.odom_from_body = T_odom_body;
frame.cloud = deskewed_body_cloud;
auto result = backend.ingest(frame);
backend.wait();
auto state = backend.snapshot(); // 优化轨迹、回环边、T_map_odom
backend.saveMap("optimized.pcd", 0.2);
```

库会复制/过滤输入点云，任务使用不可变快照；输入 ID 允许有间断，但必须严格递增。关键帧始终入图，排队过载仅淘汰旧检测任务。异步配准得到 `T_historical_current`，只向既有节点加边；迟到回环按最新图节点计算当前校正。停止生产者后再 wait/save/destroy。更新回调可调用 snapshot，但不能重入 ingest/wait 或销毁后端；日志回调可能从不同线程调用。

`examples` 可读取任意 LIO 导出的清单，逐行格式为 `id stamp_ns tx ty tz qx qy qz qw body_cloud.pcd`；输出合并优化地图。

## 前端位姿如何接入优化图

令 `O_i = odom_pose` 为前端原始位姿，`X_i = map_pose` 为图中的优化位姿。RPGO 保存原始位姿，通过相邻原始位姿计算里程计边，并在上一节点的优化位姿上接续新节点：

```text
里程计边测量：Z_(i-1,i) = inverse(O_(i-1)) * O_i
新节点初值：  X_i_initial = X_(i-1) * Z_(i-1,i)
当前校正：    T_map_odom = X_latest * inverse(O_latest)
后续位姿接续：X_new_initial = T_map_odom * O_new
```

这些运算均为 SE(3) 变换复合。首节点使用原始位姿并添加先验；之后的原始绝对位姿不会直接作为地图系位姿。回环更新全部图节点的 `map_pose`，保留原始 `odom_pose` 和里程计测量。异步回环返回时，校正使用图中最新节点，回环边仍连接原来的两个端点。

默认 `kimera_pcm` 模式在新增里程计节点时传播位姿，回环更新时执行 PCM 筛选与 LM；`isam2` 模式在新增节点时也调用 iSAM2 更新。上述新节点初值规则两种模式共用，优化器可进一步调整估计。

公式、数值示例与代码对应见 [关键帧与里程计图的建立](docs/loop_pgo_path.md#3-关键帧与里程计图的建立) 和 [最新 map→world 修正和前端输出](docs/loop_pgo_path.md#18-最新-mapworld-修正和前端输出)。

## 输出与保存

沿用 `/lio_slam/odom`、`/lio_slam/path`、`/lio_slam/map`、`/lio_slam/loop_markers`。`/lio_slam/keyframe` 由 RPGO 发布已接收关键帧，类型改为 `rpgo/msg/KeyFrame`，可供 GLIM 导出工具录制。

`/lio_slam/odom` 在关键帧入图或回环图更新时发布最新关键帧的优化位姿，时间戳为该关键帧时间，不是每条前端里程计消息对应的高频输出。高频地图系位姿可由当前 `T_map_odom` 与同一时刻的前端位姿复合获得；历史优化轨迹和地图则逐帧使用各节点自己的 `map_pose`。

TF 为 `map_frame_id → odom_frame_id → body_frame_id`；前端负责后一段。PGO 校正仅通过第一段和优化输出体现，前端状态连续。TF 时间来自输入数据，不以墙钟推进。

```bash
MAP_PATH="/path/to/reference_map.pcd"
ros2 launch rpgo rpgo.launch.py save_map_path:="$MAP_PATH" save_map_on_shutdown:=true
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

先停止输入再调用保存服务。保存等待配准队列完成，使用全部保留关键帧，不受可视化帧数上限影响。正常退出可自动保存；导出采用完整写入后原子替换。

## 验证记录

见 [拆分验证记录](docs/validation.md)。
