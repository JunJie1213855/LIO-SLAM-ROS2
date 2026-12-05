# SOLiD for ROS 2 Humble

本工作区仅保留 ROS 2 接口和共享 C++ 算法。ROS 1、macOS 脚本及 pip/pybind11 包装已移除。Python 编写的 ROS 2 launch 和消息适配脚本仍保留。

工作区位置为 `src/Descriptor/SOLID`，ROS 包仍为 `solid_ros`、`solid_multi_session`。这个目录提供 SOLiD 描述子核心及独立 ROS 2 节点。主流程由 RPGO 做在线 SOLiD 检索和录制，由 SessionAlign 调用 SOLiD 多会话算法。

OpenLMM 的 SOLiD 插件也编译复用 `cpp/src/extractor.cpp`，由本目录统一提供提取、相似度和 yaw 匹配算法。OpenLMM 自己保留 JSON 参数转换、yaw 约定转换和插件动态库构建，见 [共享描述子说明](../../Lifelong/uni-mapper/README.md#shared-descriptor-algorithms)。

- [Unitree 双 Session 录制与统一对齐](../../../docs/quickstart.md#二unitree-四阶段流程)
- [将同一批 session 交给 LT-SLAM / Removert](../../../docs/3.lifelong_removert.md)
- [SOLiD 对齐结果转 HBA / BALM2](../../../docs/quickstart.md#已有-solid-结果直接运行-ba)

## 目录

- `cpp/`：描述子、关键帧、session 保存、GICP 与图优化核心；由 ROS 2 包编译。`COLCON_IGNORE` 只阻止重复包发现，不影响 `add_subdirectory()`。
- `slam/common/ros2/`：`solid_ros`，接收点云和里程计，保存 session，可选单会话闭环。
- `tools/multi-session-slam/ros2/`：`solid_multi_session`，跨会话检索、配准、一致性检查与联合优化。
- `slam/config/` 包含通用传感器配置和 Unitree、UrbanNav 配置，随 `solid_ros` 安装。
- `cpp/third_party/nanoflann.hpp`：唯一内置第三方源码，用于 KD-tree 检索。可选里程计子模块及其适配入口已删除；Eigen、PCL、GTSAM、yaml-cpp 使用系统安装。

## 构建与运行

`solid_multi_session` 随工作区默认构建。需要用 `solid_ros` 独立录制时，在工作区根目录安装依赖后执行以下命令。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select solid_ros solid_multi_session --packages-skip
source "$WS_DIR/install/setup.bash"
```

### 独立录制与对齐

在录制时选择匹配外参的 SOLiD YAML 与前端话题。实时输入用 `use_sim_time:=false`。使用 bag 时在另一个已加载工作区的终端设置 `BAG_DIR` 并执行 `ros2 bag play "$BAG_DIR" --clock`。

```bash
SOLID_CONFIG="/path/to/solid.yaml"
CLOUD_TOPIC="/lio/cloud_world_dense"
ODOM_TOPIC="/lio/odom"
SESSION_DIR="/path/to/new/reference_session"

ros2 launch solid_ros solid.launch.py \
  config:="$SOLID_CONFIG" cloud_topic:="$CLOUD_TOPIC" odom_topic:="$ODOM_TOPIC" \
  save_dir:="$SESSION_DIR" use_sim_time:=true rviz:=true
```

分别录制参考、查询会话，每段正常退出后保存位姿图。已有会话可直接对齐。旧版 launch 通过空格拆分输入列表，因此下列会话路径不能含空格。需要统一清单或含空格路径时，用 [SessionAlign](../../Lifelong/SessionAlign/README.md)。

```bash
REFERENCE="/path/to/reference_session"
QUERY="/path/to/query_session"
ALIGN_CONFIG="$(ros2 pkg prefix --share solid_multi_session)/config/lidar.yaml"
ALIGN_OUTPUT="/path/to/new/aligned"

ros2 launch solid_multi_session align.launch.py \
  sessions:="$REFERENCE $QUERY" config:="$ALIGN_CONFIG" save_dir:="$ALIGN_OUTPUT" rviz:=true
```

无需构建根目录 Python 扩展，也无需指定嵌套的 SOLiD 包路径。工作区统一 GTSAM 编译和运行路径。

输入：去畸变点云、与之同步的连续里程计。世界系点云需 `input.cloud_in_world: true`；`input.extrinsic` 为传感器在里程计机体系中的位姿。

单会话闭环通过 YAML `loop_closing.enable` 控制。关闭时仍提取描述子和保存 session；跨会话合并是独立节点。

Session 保存 `Scans/` 局部坐标点云、`SOLiDs/`、`singlesession_posegraph.g2o` 和时间戳。运行时逐帧保存点云与描述子，正常 Ctrl-C 退出时补齐位姿图。合并不会自动清除动态点或过期地图点。

兼容导出还包含 `SCDs/`，可直接供 LT-SLAM 检索。SOLiD 对齐与 LT-SLAM 对齐分别消费原始 session，无需串行执行；原始数据保留，对比结果写入不同的新目录。SOLiD 对齐保存 KITTI/TUM 轨迹和匹配 CSV，合并点云通过 `/solid_ms/map` 发布，当前不自动写出 `merged.pcd`。

录制时选择与传感器匹配的 profile。`unitree_l1_no_loop` 保留 session、关闭在线图优化；`unitree_l1` 和 `urbannav` 开启在线闭环。同一 TF 树中不要同时运行 SOLiD 与 RPGO 校正后端。

## RViz 显示

在线与合并视图默认黑底，轨迹宽度 0.04 m，闭环边为 0.03 m 红线，连接处显示直径 0.25 m 的红色位姿球。同一关键帧参与多条边时只显示一个球；开启在线闭环时只画已验收回环，关闭时红色标记仍表示检索候选。

在线节点每次同步扫描都发布 `/solid/odometry` 和 `map → solid_robot` TF，包括关闭闭环的录制模式。RViz 显示坐标轴与帧名，默认镜头跟随 `solid_robot`；需要查看完整地图时，在 Views 中将 Target Frame 改为 `map` 并缩放。已有的 `map → odom` 校正与前端 TF 链保留。

离线合并显示 `solid_ms/session_0_start`、`solid_ms/session_0_end` 等已对齐会话的起点/末帧静态 TF。它们对应保存的传感器位姿，不是当前实时机器人；未对齐会话不发布这些 TF。修改 RViz 默认配置后，关闭旧 RViz 并通过相应 launch 重新打开。

算法论文与许可见 `CITATION.cff` 和 `LICENSE`。C++ 核心接口见 `cpp/README.md`。

<a id="parameters"></a>
## 执行参数说明

上文“独立录制与对齐”给出两个包的完整命令。独立运行与 RPGO 在线模式任选一条；
统一四阶段流程的在线录制使用 RPGO，离线用 SessionAlign 的 `method: solid`。

| 入口与 Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `solid_ros`：`config` | `kitti` | 包内 profile 名或算法 YAML 路径，不是 ROS `--params-file` |
| `cloud_topic` / `odom_topic` | `/cloud` / `/odom` | 去畸变点云和连续里程计输入 |
| `save_dir` | 空 | 覆盖 Session 保存目录 |
| `use_sim_time` | `true` | 使用 `/clock`；实机设 `false` |
| `rviz` | `true` | 是否启动 RViz |
| `solid_multi_session`：`sessions` | 必填 | 空格分隔的 Session 目录列表，第一项为参考，路径本身不能含空格 |
| `config` | 包内 `config/lidar.yaml` | 多会话检索、几何验证和图优化 YAML |
| `save_dir` | 空 | 对齐输出目录，使用新的目录 |
| `rviz` | `true` | 是否启动离线显示 |

[在线配置](slam/config/kitti.yaml) 的主要字段：

| YAML 参数 | 含义 |
| --- | --- |
| `solid.fov_up` / `solid.fov_down` | 上下垂直视场，度；下方通常为负值 |
| `solid.num_angle` / `solid.num_range` / `solid.num_height` | 水平、距离、高度分箱数 |
| `solid.min_range` / `solid.max_range` / `solid.voxel_size` | 有效量程与输入采样尺度，米 |
| `keyframe.dist` / `keyframe.angle_deg` | 关键帧位移与转角门槛，米/度 |
| `submap.scans` / `submap.max_dist` | 每个描述子累积的扫描数、路程范围，米；距离 `0` 不限 |
| `loop.exclude_recent` / `loop.min_score` / `loop.max_candidates` | 近邻排除帧数、相似度下限、候选数量 |
| `input.cloud_in_world` | `true` 表示输入点已在里程计世界系 |
| `input.extrinsic` | 实际传感器与里程计机体系的外参，按所选 profile 填写 |
| `loop_closing.enable` | 单会话闭环开关，关闭仍可录制 |
| `loop_closing.icp_max_fitness` | 配准误差均方上限，平方米，越小越严格 |

[多会话配置](tools/multi-session-slam/config/lidar.yaml) 中：

| YAML 参数 | 含义 |
| --- | --- |
| `retrieval.min_score` / `retrieval.knn` | 相似度下限及重评分近邻数 |
| `retrieval.candidate_stride` / `retrieval.max_verifications` | 查询关键帧间隔及几何验证预算 |
| `verification.submap_keyframes` | 候选两侧累积的子图邻域帧数 |
| `verification.scan_voxel` / `verification.icp_voxel` | 扫描、子图配准采样尺度，米 |
| `verification.icp_max_dist` / `verification.icp_max_fitness` | 对应距离上限（米）与配准误差均方上限（平方米） |
| `consensus.trans` / `consensus.rot_deg` / `consensus.min_inliers` | 回环变换一致性的平移/旋转容差和最少一致约束数 |
| `graph.odom_sigma_trans` / `graph.odom_sigma_rot_deg` | 里程计边噪声，米/度 |
| `graph.loop_sigma_trans` / `graph.loop_sigma_rot_deg` / `graph.iterations` | 回环边噪声与优化迭代上限 |

同样名为 ICP 分数的参数在不同包中方向可能不同；这里 `icp_max_fitness` 是误差上限。
