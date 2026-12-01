# SOLiD for ROS 2 Humble

本工作区仅保留 ROS 2 接口和共享 C++ 算法。ROS 1、macOS 脚本及 pip/pybind11 包装已移除。Python 编写的 ROS 2 launch 和消息适配脚本仍保留。

工作区位置为 `src/Descriptor/SOLID`，ROS 包仍为 `solid_ros`、`solid_multi_session`。这个目录提供 SOLiD 描述子核心及独立 ROS 2 节点。主流程由 RPGO 做在线 SOLiD 检索和录制，由 SessionAlign 调用 SOLiD 多会话算法。

- [Unitree 双 Session 录制与统一对齐](../../../docs/quickstart.md#二unitree-四阶段流程)
- [将同一批 session 交给 LT-SLAM / Removert](../../../docs/lt_mapper_lifelong.md)
- [SOLiD 对齐结果转 HBA / BALM2](../../../docs/quickstart.md#已有-solid-结果直接运行-ba)

## 目录

- `cpp/`：描述子、关键帧、session 保存、GICP 与图优化核心；由 ROS 2 包编译。`COLCON_IGNORE` 只阻止重复包发现，不影响 `add_subdirectory()`。
- `slam/common/ros2/`：`solid_ros`，接收点云和里程计，保存 session，可选单会话闭环。
- `tools/multi-session-slam/ros2/`：`solid_multi_session`，跨会话检索、配准、一致性检查与联合优化。
- `slam/config/`：通用传感器配置；工作区 Unitree、UrbanNav 配置同样安装到 `solid_ros`。
- `cpp/third_party/nanoflann.hpp`：唯一内置第三方源码，用于 KD-tree 检索。可选里程计子模块及其适配入口已删除；Eigen、PCL、GTSAM、yaml-cpp 使用系统安装。

## 构建与运行

从 SuperLIO_GLIM_ROS2 工作区根目录执行，依赖安装后：

```bash
colcon build --executor sequential
source install/setup.sh
ros2 launch solid_ros solid.launch.py --show-args
ros2 launch solid_multi_session align.launch.py --show-args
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
