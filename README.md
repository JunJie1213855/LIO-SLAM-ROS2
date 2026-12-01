# SuperLIO ROS 2：建图、回环、多会话合并与 BA

基于 Ubuntu 22.04 / ROS 2 Humble 的 LiDAR–IMU 建图定位工作区，提供独立前端、两种回环/地图合并路线，以及合并后的几何 BA。

**完整命令见 [Quickstart](docs/quickstart.md)**，包含 UrbanNav 在线回环、Unitree 双 session 录制与合并、HBA/BALM2 优化和参考地图重定位。

## 模块与数据流

| 模块 | 职责 | ROS 2 包 |
| --- | --- | --- |
| SuperLIO | IMU 传播、点云去畸变、点到面迭代 ESKF、体素地图更新 | `super_lio_slam` |
| SE(3)-LIO | SE(3) 流形 LiDAR–IMU 前端；支持 UrbanNav 接入 RPGO | `se3_lio` |
| RPGO | Scan Context 检索、fast_gicp 配准、Kimera PCM3D/LM 回环、优化地图保存 | `rpgo` |
| SOLiD | 描述子检索、可选单会话回环、session 保存 | `solid_ros` |
| SOLiD 多会话 | 跨会话检索、GICP 验证、变换共识、关键帧位姿图联合优化 | `solid_multi_session` |
| GLIM | 子图与几何因子图优化、Offline Viewer 交互合并；默认不构建 | `glim` |
| HBA | 分层 LiDAR BA，更新输入关键帧位姿 | `hba` |
| BALM2 | 基于平面几何的 BA；当前接入真实数据实验入口 | `balm2` |
| LT-Mapper | 多会话与长期地图维护工具 | `ltslam`、`removert` |

常用流程：

```text
LiDAR + IMU → SuperLIO → SOLiD session → 多会话对齐 → HBA / BALM2
                      └→ RPGO → 关键帧导出 → GLIM dump → Viewer 合并
```

SE(3)-LIO + RPGO 的 UrbanNav 组合启动：`ros2 launch rpgo se3_lio.launch.py`。
构建、数据播放和地图保存命令见 [Quickstart 第 4 节](docs/quickstart.md#4-rpgo-回环与优化地图保存)。

SuperLIO 输出连续里程计与去畸变点云。RPGO 和 SOLiD 是可选的独立回环后端；一次流程只启动所选后端，避免重复发布 `map → world`。回环不向 SuperLIO 的 ESKF 回写状态，前端 TF 为 `world → imu`。

前端支持 `fixed` 与 `adaptive` 降采样；自适应模式对估计与入图使用不同分辨率。LIO 和参考地图重定位均采用点到面观测。

## 编译与环境

本机依赖位置如下；换机器时修改相应路径：

- ROS 2：`/opt/ros/humble`；Livox 驱动 underlay：`/home/ros/ros_ws/livox_ros/install`。
- GTSAM：`/usr/local/lib/cmake/GTSAM`，由 [colcon_defaults.yaml](colcon_defaults.yaml) 统一选择。
- TEASER++：构建到当前工作区 `install/teaserpp`，用于参考地图重定位。
- PCL、Eigen、yaml-cpp、glog、gflags、OpenMP；BALM2 另需 Ceres。

首次构建或删除 `build/`、`install/`、`log/` 后，在新终端执行：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.sh
source /home/ros/ros_ws/livox_ros/install/setup.sh
python3 tools/build_teaserpp.py --jobs 1
colcon build --executor sequential
source install/setup.sh
```

TEASER++ 已安装时，日常增量构建只需 `colcon build --executor sequential`。运行终端只需从工作区根目录 `source install/setup.sh`，它会加载构建时记录的 underlay。无需额外环境脚本或手动切换 GTSAM 的 `LD_LIBRARY_PATH`。

工作区默认配置负责嵌套 RPGO 的包发现、Release、symlink-install、GTSAM 头文件/库的一致性和运行时 RPATH。`colcon list` 可查看实际构建包。`--executor sequential` 控制包间顺序；内存有限时可用 `MAKEFLAGS=-j2 colcon build --executor sequential` 限制包内 make 并行度。

GLIM 当前由 `src/glim/COLCON_IGNORE` 排除。启用方法和额外依赖见 [Quickstart 的 GLIM 部分](docs/quickstart.md#6-glim-多会话合并可选)。在命令行传入 `--cmake-args` 会覆盖默认参数列表；修改构建选项时应同步保留统一的 GTSAM/RPATH 设置，或直接修改工作区默认配置。

## SOLiD 与 GLIM 的合并区别

| 项目 | SOLiD 多会话 | GLIM Offline Viewer 路线 |
| --- | --- | --- |
| 输入 | 局部关键帧点云、SOLiD 描述子、位姿图 | 子图点云与因子图 dump |
| 对应关系 | R-SOLiD 自动检索，A-SOLiD 提供偏航初值 | 选择区域、提供初值或执行 FPFH 全局配准，再检查重叠 |
| 配准与优化 | GICP → 会话变换共识 → 关键帧位姿图 LM 优化 | ICP/GICP → 跨会话约束及几何匹配因子 → 子图位姿优化 |
| 交互 | 适合命令行批处理；当前其他会话分别直接匹配首个参考会话 | 可交互检查、修正和建立会话间约束 |
| 保存 | 对齐轨迹、匹配记录；合并点云通过话题发布 | 保存合并 dump，再通过工具导出 `merged.pcd` |

SOLiD 的在线单会话闭环采用 iSAM2，多会话工具采用 LM，二者是独立阶段。录制时使用 `config:=unitree_l1_no_loop` 可关闭单会话闭环，保留描述子与 session，之后仍可做跨会话联合优化。

两条合并路线都不会自动清除动态物体或过期地图点。`ALIGNED` 表示满足算法验收条件，仍需检查轨迹、重叠区域和墙面重影。外部关键帧转成 GLIM dump 的过程也不会补做原生 GLIM 的子图内 BA。

## 合并后的 BA

HBA/BALM2 需要局部关键帧点云及其初始位姿。SOLiD 对齐后的 TUM 位姿需与原 session 的 `Scans/` 逐帧对应；完整世界系 PCD 无法替代这些输入。[Quickstart](docs/quickstart.md#5-将-solid-合并结果用于-hba--balm2) 提供两种格式的转换与启动命令。

- **HBA**：分层处理；原地更新 `pose.json`，保留初值备份后再运行，可用独立 Viewer 查看结果。
- **BALM2**：当前 `benchmark_realworld` 将全部输入作为一个窗口优化并发布结果，尚未自动保存优化位姿或 PCD。内存随帧数、平面数量及点云规模增加。已修复 Hessian 计算中的临时矩阵泄漏，完整数据仍需按机器资源评估。

两者可从同一份 SOLiD 对齐初值分别运行。几何 BA 的效果取决于初值与平面关联，不能仅凭程序正常结束认定精度提高。

## 目录与文档

```text
src/SuperLIO_SLAM/                 前端、传感器配置、参考地图重定位
src/SuperLIO_SLAM/third_party/RPGO/ 独立回环库与 ROS 2 接口
src/SOLiD/                         普通源码目录：C++ 核心、两个 ROS 2 包
src/SOLiD/cpp/third_party/          仅保留 nanoflann.hpp
src/glim/                          GLIM 与其 ROS 2 接口，默认排除构建
src/HBA/                           分层 BA
src/BALM/                          BALM2 Humble 包；历史 BALM-old 被排除
src/lt-mapper/                     LT-SLAM 与 Removert
config/solid/                      Unitree / UrbanNav 工作区配置
colcon_defaults.yaml               默认包发现与构建参数
tools/                             TEASER++ 构建、RPGO 导出、GLIM 转换
docs/                              使用说明与数学推导
```

SOLiD 已并入主仓库，不再是子模块；内置第三方源码仅为 nanoflann，Eigen/PCL/GTSAM 等仍作为系统依赖。保留的 Git 子模块见 `.gitmodules`。

- [Quickstart](docs/quickstart.md)
- [SuperLIO 参数与话题](src/SuperLIO_SLAM/README.md)
- [RPGO 输入契约、算法和设备配置](src/SuperLIO_SLAM/third_party/RPGO/README.md)
- [SOLiD ROS 2 说明](src/SOLiD/README.md)
- [GLIM 合并各阶段与数据结构](src/glim/docs/mapping_merge_pipeline.md)
- [HBA](src/HBA/README.md) / [BALM2](src/BALM/README.md)
- [回环与位姿图理论](docs/loop_pgo_path.md) / [重定位数学说明](docs/relocation_math.md)
