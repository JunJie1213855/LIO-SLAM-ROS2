# LIO-SLAM-ROS2（slim 最简版）

Ubuntu 22.04 / ROS 2 Humble 的 LiDAR 定位、回环优化和长期地图维护工作区。`slim` 分支只保留以下功能线：

| 保留项目 | 位置 / ROS 包 | 职责 |
| --- | --- | --- |
| KISS-ICP | `src/Location/KISS-ICP` / `kiss_icp` | 纯 LiDAR 里程计基线，可选择使用 |
| Super-LIO | `src/Location/SuperLIO` / `super_lio_slam` | LiDAR–IMU 里程计、局部地图、TF，以及参考地图重定位 |
| SOLiD 描述子 | `src/Descriptor/SOLID` 的 `cpp/` 与 `solid_ros` | SOLiD 描述子提取和独立录制；RPGO 也直接编译其核心 |
| RPGO | `src/RPGO` / `rpgo` | 基于 SOLiD 的回环检测、配准、PCM3D + iSAM2 优化、Session 录制和离线补检 |
| SOLiD 地图合并 | `src/Descriptor/SOLID/tools/multi-session-slam/ros2` / `solid_multi_session` | 跨会话检索、GICP 验证、会话变换共识和联合图优化 |
| ELitePP | `src/Lifelong/ELitePP`（Python） | 顺序配准多个 Session、按体素统计清理动态点并累计长期地图 |
| FreeDOM | `src/Lifelong/FreeDOM` / `freedom` | 在线或离线基于自由空间估计去除动态点 |
| NavMap / OccMap2D | `src/NavMap` / `navmap_ros`（运行）、`mapconversion_msgs`（消息） | 将 LIO / RPGO 的逐帧扫描与位姿转为 OctoMap、二维导航地图和高度图 |

`SE(3)-LIO`、Scan Context、HBA/BALM2、LAMM/M-detector、SessionAlign 和 OpenLMM 已从该分支移除。ELitePP、FreeDOM 和 SOLiD 多会话合并是并列的独立工具，不再有统一离线编排器。

## 数据流

```text
LiDAR + IMU ──> Super-LIO ──┐
LiDAR ───────> KISS-ICP ────┴─> RPGO（SOLiD 回环 + PGO + Session）
                                  │
                 ┌────────────────┴─────────────────┐
                 ▼                                  ▼
      solid_multi_session                  ELitePP / FreeDOM
      SOLiD 多会话对齐                      长期更新 / 动态点清理

Super-LIO 还可加载参考 PCD + 同坐标系 Session 做参考地图重定位。
```

RPGO 是闭环优化的唯一在线后端。前端只输出连续里程计和去畸变扫描；RPGO 在独立进程里维护因子图，发布 `map→odom` 校正，不反写前端滤波器。详细说明见 [RPGO README](src/RPGO/README.md)。

## 标准 Session（SOLiD-only）

RPGO 录制的 Session 包含：

```text
<session>/
├── Scans/                 传感器系局部关键帧
├── SOLiDs/                R-SOLiD 与 A-SOLiD 描述子
├── times.txt
├── odom_poses.txt
├── optimized_poses.txt
├── posegraph.g2o
├── optimized_map.pcd
└── session.yaml           SOLiD 几何和对齐信息
```

不再生成 `SCs/`、`SCDs/` 或 `session.yaml` 的 `scan_context` 字段，也不接受 `descriptor=sc`。旧 Session 只要含 `SOLiDs/` 仍可处理；只有 SC 缓存的旧 Session 不再兼容。

## 构建

先准备 ROS 2 Humble、GTSAM（含 unstable）、ROBIN/PMC 和独立编译的 `livox_ros_driver2`。GTSAM 默认路径与编译约定在 [colcon_defaults.yaml](colcon_defaults.yaml)，共享配准依赖见 [thirdparty/README.md](thirdparty/README.md)。

```bash
source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"

cd /home/ros/rosws/LIO-SLAM-ROS2
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash
```

`kiss_icp`、`solid_ros`、`solid_multi_session`、`rpgo`、`super_lio_slam`、`freedom` 默认都参与构建。ELitePP 不是 ROS 包，需在使用的 Python 环境中单独安装：

```bash
python3 -m pip install -e src/Lifelong/ELitePP
```

## 主要入口

- Super-LIO：`ros2 launch super_lio_slam lio.launch.py sensor_config:=<yaml>`；重定位用 `relocation.launch.py`。见 [SuperLIO README](src/Location/SuperLIO/README.md)。
- KISS-ICP：`ros2 launch kiss_icp odometry.launch.py`。见 [KISS-ICP README](src/Location/KISS-ICP/README.md)。
- RPGO：`ros2 launch rpgo rpgo.launch.py ...`，SOLiD-only 配置、Session 和离线 GUI 见 [RPGO README](src/RPGO/README.md)。
- SOLiD 独立录制 / 对齐：`ros2 launch solid_ros solid.launch.py`、`ros2 launch solid_multi_session align.launch.py`。见 [SOLiD README](src/Descriptor/SOLID/README.md)。
- ELitePP：`elitepp-run configs/<config>.yaml`。见 [ELitePP README](src/Lifelong/ELitePP/README.md)。
- FreeDOM：`ros2 launch freedom run_freedom.launch.py`，或离线 `ros2 run freedom freedom_offline ...`。见 [FreeDOM README](src/Lifelong/FreeDOM/README.md)。
- 查看与离线 RPGO 工具见 [tools/README.md](tools/README.md)。

## 导航地图（Airy 示例）

编译 NavMap 后，运行 `ros2 launch navmap_ros robosense_airy.launch.py mode:=lio`，或用 `mode:=rpgo` 启动回环优化地图；随后播放 Airy bag。同时输出 UGV 地图 `/map` 和 UAV 地图 `/mapUAV`；`map_view:=ugv/uav` 选择 RViz 初始显示。配置均放在各包的 `config/` 目录。完整命令和坐标系约定见 [NavMap 使用说明](src/NavMap/README.md)；分辨率、净空、坡度换算和调参顺序见 [关键参数说明](src/NavMap/navmap_ros/README.md#关键参数)。

## 验证

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ctest --test-dir build/rpgo --output-on-failure
OMP_NUM_THREADS=4 python3 -m unittest discover -s tests -v
```

回归测试的依赖与覆盖范围见 [tests/README.md](tests/README.md)。
