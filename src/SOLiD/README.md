# SOLiD for ROS 2 Humble

本工作区仅保留 ROS 2 接口和共享 C++ 算法。ROS 1、macOS 脚本及 pip/pybind11 包装已移除。Python 编写的 ROS 2 launch 和消息适配脚本仍保留。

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

算法论文与许可见 `CITATION.cff` 和 `LICENSE`。C++ 核心接口见 `cpp/README.md`。
