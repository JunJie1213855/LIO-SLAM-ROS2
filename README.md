# LIO-SLAM-ROS2

面向 Ubuntu 22.04 / ROS 2 Humble 的 LiDAR–IMU 工作区，覆盖里程计、回环、多会话对齐、长期地图更新和离线几何优化。构建和数据集串联示例见 [Quickstart](docs/quickstart.md)；各包的执行方法与参数表见其中的[功能包索引](docs/quickstart.md#功能包执行与参数索引)。

## 视频演示

点击封面或下方链接查看演示短片（每段 20 秒，无音频）。

| | |
| --- | --- |
| **SE3LIO 自适应体素化**<br>[![SE3LIO 自适应体素化](docs/media/se3lio-adaptive-voxelization.jpg)](docs/media/se3lio-adaptive-voxelization.mp4)<br>[▶ 查看 20 秒演示](docs/media/se3lio-adaptive-voxelization.mp4) | **UrbanNav 回环检测**<br>[![UrbanNav 回环检测](docs/media/urbannav-loop-closure.jpg)](docs/media/urbannav-loop-closure.mp4)<br>[▶ 查看 20 秒演示](docs/media/urbannav-loop-closure.mp4) |
| **NCLT 离线 RPGO**<br>[![NCLT 离线 RPGO](docs/media/nclt-offline-rpgo.jpg)](docs/media/nclt-offline-rpgo.mp4)<br>[▶ 查看 20 秒演示](docs/media/nclt-offline-rpgo.mp4) | **LiLOC 地图合并**<br>[![LiLOC 地图合并](docs/media/liloc-mapmerge.jpg)](docs/media/liloc-mapmerge.mp4)<br>[▶ 查看 20 秒演示](docs/media/liloc-mapmerge.mp4) |
| **NCLT 重定位**<br>[![NCLT 重定位](docs/media/nclt-relocalization.jpg)](docs/media/nclt-relocalization.mp4)<br>[▶ 查看 20 秒演示](docs/media/nclt-relocalization.mp4) | **UrbanNav 重定位**<br>[![UrbanNav 重定位](docs/media/urbannav-relocalization.jpg)](docs/media/urbannav-relocalization.mp4)<br>[▶ 查看 20 秒演示](docs/media/urbannav-relocalization.mp4) |

## 四阶段流程

![四阶段流程从左上向右，再向下和向左，左侧开口](docs/workflow.svg)

在线描述子和离线对齐方法可以独立选择。RPGO 默认使用 SC，并通过 ROS 2 分别接入两套前端。录制同时保存两种描述子，同一批 Session 可用于两种离线对齐。只需要在线建图时，可在 RPGO 阶段保存优化地图。运行命令见 [Quickstart 四阶段流程](docs/quickstart.md#二unitree-四阶段流程)。

## 项目组成

| 项目 | 职责 | ROS 2 包 |
| --- | --- | --- |
| [SuperLIO](src/Location/SuperLIO/README.md) | 去畸变、IMU 传播、迭代 ESKF 和局部地图更新，也支持参考 PCD 重定位 | `super_lio_slam` |
| [SE3LIO](src/Location/SE3LIO/README.md) | 基于 SE(3) 流形的 LiDAR–IMU 前端 | `se3_lio` |
| [KISS-ICP](src/Location/KISS-ICP/ros/README.md) | 纯 LiDAR 里程计及累积地图显示 | `kiss_icp` |
| [RPGO](src/RPGO/README.md) | 在线回环与离线补检共用 KISS-Matcher 粗配准和 small_gicp 精配准，也可直接精配准。在线使用 iSAM2 增量求解 | `rpgo` |
| [Scan Context](src/Descriptor/SC/README.md) | 点云地点识别、航向估计及独立描述子提取 | `scancontext_ros2` |
| [SOLiD](src/Descriptor/SOLID/README.md) | R-SOLiD 地点检索、A-SOLiD 航向估计，以及独立录制和对齐兼容入口 | `solid_ros`、`solid_multi_session` |
| [SessionAlign](src/Lifelong/SessionAlign/README.md) | 共用入口和标准 Session 输出，支持 SOLiD、LT-SLAM、LAMM 和 Uni-Mapper | `session_align` |
| [LT-Mapper](src/Lifelong/LT-Mapper/README.md) | LT-SLAM 以 SC、ICP 和锚点图对齐双会话，Removert 做动态清理和变化检测 | `ltslam`、`removert` |
| [HBA](src/BA/HBA/README.md) / [BALM2](src/BA/BALM/README.md) | 分层 BA / 基于平面约束的 BA | `hba`、`balm2` |
| [LAMM](src/Lifelong/LAMM/README.md) | 几何描述子多会话合并与动态点双向清理 | `btc_loop`、`m_detector` |
| [ELite](src/Lifelong/ELite/README.md) | 瞬态评分驱动的长期地图更新 | `elite` |
| [OpenLMM](src/Lifelong/uni-mapper/README.md) | 模块化多会话合并、图优化与地图更新 | `open_lmm`、`open_lmm_ros` |

## 实现文档

1. [LIO 前端、在线回环与 RPGO 录制](docs/1.lio_loop_rpgo.md)
2. [多会话地图对齐](docs/2.map_merge.md)
3. [LT-Removert 变化检测与地图更新](docs/3.lifelong_removert.md)
4. [LiDAR 地图 BA](docs/4.lidar_mapba.md)
5. [参考地图重定位](docs/5.relocation.md)
6. [点云地图与运行状态可视化](docs/6.visualization.md)

在线运行时，先启动一个 LIO 前端，再独立启动 RPGO。回放数据包时，两者使用同一个 `/clock`。UrbanNav 的 SE(3)-LIO 配置、RPGO 配置和回放命令见 [UrbanNav 示例](docs/quickstart.md#三urbannav-在线回环与地图保存)。

离线对齐、地图更新和 BA 依次使用 `session_align` 包的 `align.launch.py`、`update.launch.py` 和 `ba.launch.py`。三个入口都用 `config:=...` 读取阶段 YAML。对齐结果使用 Iridescence，通过 `visualize:=false` 关闭。地图更新和 BA 使用 RViz，通过 `rviz:=false` 关闭。配置与产物的对应关系见 [SessionAlign README](src/Lifelong/SessionAlign/README.md)。

已保存的大地图默认使用 [Open3D 查看器](tools/view_global_map.py)，全量加载 PCD 并按强度着色，默认不降采样。
查看命令和显示设置见 [可视化指南](docs/6.visualization.md)。

## 阶段之间的数据

- **Session** 包含 `Scans/`、`SCDs/`、`SOLiDs/`、时间戳与 g2o。扫描在传感器局部坐标系，位姿、描述子与扫描按帧号对应。正常退出 RPGO 后位姿图完成写入。
- **合并结果** 是标准 Session，包含合并地图、共同坐标系位姿和对应扫描。`session.yaml` 记录每段源会话的帧号范围和对齐状态。SOLiD、LT-SLAM、LAMM 与 Uni-Mapper 都使用相同的输出格式。
- **地图更新和 BA** 先用双会话对齐结果做变化检测，分别筛选两边原扫描的稳定观测，再用 HBA 或 BALM2 优化对应位姿。优化后按更新规则重建 `final_map.pcd`。

## 目录结构

```markdown
- src/
  - Location/
    - SuperLIO/
    - SE3LIO/
  - Descriptor/
    - SC/
    - SOLID/
      - slam/config/（独立 SOLiD 的传感器配置）
  - RPGO/
  - Lifelong/
    - SessionAlign/
    - LT-Mapper/
      - ltslam/
      - ltremovert/
  - BA/
    - HBA/
    - BALM/
- tools/：可直接运行的工具，内部模块位于 `tools/core/`
- thirdparty/：工作区共享第三方源码和依赖说明
  - small_gicp/：CPU GICP / VGICP 精配准
  - kiss-matcher-simplify/：KISS-Matcher 粗配准
- tests/：工作区工具的回归测试
- docs/：Quickstart 和模块指南
- colcon_defaults.yaml：工作区构建设置
```

- [Quickstart](docs/quickstart.md)
- [第三方依赖](thirdparty/README.md)
- [工具说明](tools/README.md)
- [测试说明](tests/README.md)
- [重定位数学说明](docs/relocation_math.md)
