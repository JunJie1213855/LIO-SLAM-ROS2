# SuperLIO ROS 2

面向 Ubuntu 22.04 / ROS 2 Humble 的 LiDAR–IMU 工作区，覆盖里程计、回环、多会话对齐、长期地图更新和离线几何优化。构建、启动参数和数据集示例见 [Quickstart](docs/quickstart.md)。编译十分简单，只需要满足livox 的驱动和 ros wrapper 即可：
```bash
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source ${LIVOX_WS}/livox_ros/install/setup.bash

git submodule update --init --recursive
python3 tools/build_teaserpp.py --jobs 12
colcon build
source install/setup.bash
```

## 四阶段流程

| 阶段 | 选择 | 输入 → 输出 |
| --- | --- | --- |
| 1. 前端 LIO | SuperLIO 或 SE(3)-LIO | LiDAR、IMU → 连续位姿、局部地图和去畸变点云 |
| 2. 单会话回环与录制 | RPGO，检索可选 SC 或 SOLiD | 同步位姿、去畸变扫描 → 校正轨迹、地图和完整 Session |
| 3. 多会话对齐 | SessionAlign，算法可选 SOLiD Multi-session 或 LT-SLAM | 多个 Session → 公共坐标系的逐帧位姿和对齐状态 |
| 4. 地图更新与 BA | LT-Removert → HBA 或 BALM2 | 对齐扫描 → 变化检测、更新地图、BA 位姿与最终地图 |

在线描述子和离线对齐方法可以独立选择。RPGO 默认使用 SC，并通过 ROS 2 分别接入两套前端。录制同时保存两种描述子，离线对齐无需重新录制。运行命令见 [Quickstart 四阶段流程](docs/quickstart.md#二unitree-四阶段流程)。

## 项目组成

| 项目 | 职责 | ROS 2 包 |
| --- | --- | --- |
| [SuperLIO](src/Location/SuperLIO/README.md) | 去畸变、IMU 传播、迭代 ESKF 和局部地图更新，也支持参考 PCD 重定位 | `super_lio_slam` |
| [SE3LIO](src/Location/SE3LIO/README.md) | 基于 SE(3) 流形的 LiDAR–IMU 前端 | `se3_lio` |
| [RPGO](src/RPGO/README.md) | 共用关键帧选择、GICP、TF 和位姿图，求解可选 PCM3D + LM 或 iSAM2 | `rpgo` |
| [Scan Context](src/Descriptor/SC/README.md) | 点云地点识别、航向估计及独立描述子提取 | `scancontext_ros2` |
| [SOLiD](src/Descriptor/SOLID/README.md) | R-SOLiD 地点检索、A-SOLiD 航向估计，以及独立录制和对齐兼容入口 | `solid_ros`、`solid_multi_session` |
| [SessionAlign](src/Lifelong/SessionAlign/config/align.yaml) | 共用入口和输出格式，分派给 SOLiD Multi-session 或 LT-SLAM | `session_align` |
| [LT-Mapper](docs/lt_mapper_lifelong.md) | LT-SLAM 以 SC、ICP 和锚点图对齐双会话，Removert 做动态清理和变化检测 | `ltslam`、`removert` |
| [HBA](src/BA/HBA/README.md) / [BALM2](src/BA/BALM/README.md) | 分层 BA / 基于平面约束的 BA | `hba`、`balm2` |
| [GLIM](src/Lifelong/glim/README.md) | 独立可选的子地图和因子图建图、合并工具 | `glim`，默认排除 |

## 阶段之间的数据

- **Session** 包含 `Scans/`、`SCDs/`、`SOLiDs/`、时间戳与 g2o。扫描在传感器局部坐标系，位姿、描述子与扫描按帧号对应。正常退出 RPGO 后位姿图完成写入。
- **对齐结果** 由 `alignment.yaml` 和 `poses/<会话名>.txt` 组成。算法都输出公共坐标系的 KITTI 位姿和原 Session 路径。未对齐会话在清单中标记，供下游阻止误用。
- **地图更新和 BA** 先用双会话对齐结果做变化检测，分别筛选两边原扫描的稳定观测，再用 HBA 或 BALM2 优化对应位姿。优化后按更新规则重建 `final_map.pcd`。

## 目录结构

```text
src/
  Location/
    SuperLIO/
    SE3LIO/
  Descriptor/
    SC/
    SOLID/
  RPGO/
  Lifelong/
    SessionAlign/
    LT-Mapper/
      ltslam/
      ltremovert/
    glim/
  BA/
    HBA/
    BALM/
config/solid/              独立 SOLiD 的传感器配置
tools/                     数据转换、查看器、Removert 与 BA 交接
docs/                      Quickstart 和模块指南
colcon_defaults.yaml       工作区构建设置
```

- [Quickstart](docs/quickstart.md)
- [LT-Mapper 使用与数据格式](docs/lt_mapper_lifelong.md)
- [工具说明](tools/README.md)
- [回环与位姿图原理](docs/loop_pgo_path.md)、[重定位数学说明](docs/relocation_math.md)
