# SuperLIO ROS 2：定位、回环、多会话与 BA

面向 Ubuntu 22.04 / ROS 2 Humble 的 LiDAR–IMU 工作区，覆盖连续里程计、在线回环、多会话地图合并、长期地图更新和离线几何优化。

本页介绍各项目的职责、相互关系和整体使用流程。**环境配置、构建命令、启动参数和数据集示例统一见 [Quickstart](docs/quickstart.md)。**

## 项目组成

### Location：里程计与在线位姿图优化

| 项目 | 主要职责 | ROS 2 包 |
| --- | --- | --- |
| [SuperLIO](src/Location/SuperLIO/README.md) | LiDAR–IMU 前端：点云去畸变、IMU 传播、迭代 ESKF 和局部地图更新，输出连续里程计与点云；也支持基于参考地图的重定位。 | `super_lio_slam` |
| [SE3LIO](src/Location/SE3LIO/README.md) | 基于 SE(3) 流形的 LiDAR–IMU 前端，可作为另一种里程计方案，通过 ROS 2 点云和里程计接口接入 RPGO。 | `se3_lio` |
| [RPGO](src/Location/RPGO/README.md) | 独立回环与位姿图优化后端。当前使用 Scan Context 检索、fast_gicp 几何验证，默认采用 PCM3D + LM 筛选与优化回环，也可选择 iSAM2，输出校正轨迹和地图。 | `rpgo` |

SuperLIO 与 SE3LIO 负责连续运动估计，RPGO 消费前端输出进行全局校正。当前回环校正通过后端轨迹、地图与 TF 表达，不回写 SuperLIO 的 ESKF 状态。

### Descriptor：地点识别与回环候选检索

| 项目 | 主要职责 | ROS 2 包 |
| --- | --- | --- |
| [Scan Context（SC）](src/Descriptor/SC/README.md) | 将点云编码为极坐标描述子，用于地点检索和航向角估计。RPGO 引用这里的核心实现；独立 ROS 2 节点可提取描述子并发布图像。 | `scancontext_ros2` |
| [SOLiD](src/Descriptor/SOLID/README.md) | 使用 R-SOLiD 检索地点、A-SOLiD 估计航向角。当前目录还保留 session 录制、单会话回环和多会话对齐工具，支持 GICP 验证、会话变换共识初始化与位姿图优化。 | `solid_ros`、`solid_multi_session` |

SC 与 SOLiD 都是描述子方法，负责寻找“可能到过同一地点”的候选；几何配准和图优化由使用它们的后端完成。当前目录分类已完成，SOLiD 的后端仍独立保留，RPGO 和 LT-SLAM 尚未提供统一的 SC / SOLiD 切换接口。

### Lifelong：多会话对齐与长期地图维护

| 项目 | 主要职责 | ROS 2 包 |
| --- | --- | --- |
| [LT-Mapper](docs/lt_mapper_lifelong.md) | 包含 LT-SLAM 和 Removert。LT-SLAM 使用 SC 检索、ICP 配准及会话锚点与关键帧联合优化，将两次采集对齐；Removert 使用对齐后的轨迹和扫描，执行动态点清理、变化检测与地图更新。 | `ltslam`、`removert` |
| [GLIM](src/Lifelong/glim/README.md) | 基于子地图与因子图的建图、优化和多会话合并工具，提供离线查看与交互式合并路线，作为可选工程保留。 | `glim`，默认不参与构建 |

SOLiD 多会话工具与 LT-SLAM 是两条可选对齐路线：前者将查询会话直接匹配到首个参考会话，后者当前处理一个 central / query 会话对，并可继续接 Removert 更新地图。SOLiD 录制器同时生成 SOLiD 和兼容 SC 的描述子，同一批完整 session 可用于比较这两种方法。

GLIM 当前由 `COLCON_IGNORE` 排除，需要额外依赖；工作区转换工具仍有旧源码路径待适配。使用条件与现有限制见 [Quickstart 第 6 节](docs/quickstart.md#6-glim-多会话合并可选)。

### BA：离线点云几何优化

| 项目 | 主要职责 | ROS 2 包 |
| --- | --- | --- |
| [HBA](src/BA/HBA/README.md) | 分层 LiDAR Bundle Adjustment，通过分层组织局部优化改善轨迹与地图的几何一致性。 | `hba` |
| [BALM2](src/BA/BALM/README.md) | 基于点云平面几何约束的 Bundle Adjustment，联合优化多帧位姿；当前使用 BALM 2.0 实现。 | `balm2` |

BA 需要局部关键帧点云和逐帧对应的初始位姿。建议先完成回环或会话对齐，再进行几何优化；合并后的整张 PCD 不能替代这些输入。当前提供 SOLiD 对齐结果到 BA 输入的转换流程，输出与保存方式见 [Quickstart 第 5 节](docs/quickstart.md#5-将-solid-合并结果用于-hba--balm2)。

## 整体使用流程

根据目标选择流程中的分支，无需依次运行所有模块：

```text
LiDAR + IMU
  │
  ├─ SuperLIO / SE3LIO → RPGO → 优化轨迹与地图 PCD
  │
  └─ SuperLIO → SOLiD 录制器
                   ├─ 在线回环 → 校正轨迹与地图
                   └─ 保存完整 session
                          ├─ SOLiD 多会话对齐 → HBA / BALM2
                          └─ LT-SLAM 双会话对齐 → Removert → 更新地图

参考地图 PCD + LiDAR / IMU → SuperLIO 重定位
```

### 1. 准备环境与传感器配置

安装 ROS 2 与算法依赖，初始化子模块并构建工作区。根据设备检查点云、IMU 话题、时间戳、外参及仿真时间配置。工作区通过 [colcon_defaults.yaml](colcon_defaults.yaml) 自动发现嵌套包并统一构建设置，默认包含 10 个 ROS 2 包。

具体步骤见 [Quickstart 第 0 节：环境与构建](docs/quickstart.md#0-环境与构建)。

### 2. 运行前端，按需启用在线回环

选择 SuperLIO 或 SE3LIO 获得连续里程计与地图。需要在线回环时，可使用 RPGO；SuperLIO 也可接 SOLiD 在线后端。同一次流程选择一个地图校正后端，避免重复发布同一 TF 校正。

- SuperLIO / SE3LIO + RPGO、优化地图保存：[Quickstart 第 4 节](docs/quickstart.md#4-rpgo-回环与优化地图保存)。
- SuperLIO + SOLiD 在线回环：[Quickstart 第 1 节](docs/quickstart.md#1-urbannavsuperlio--solid-在线回环)。
- 独立提取和查看 SC 描述子：[Quickstart 第 9 节](docs/quickstart.md#9-独立查看-scan-context)。

### 3. 为多会话合并录制完整 session

每次采集分别运行前端与 SOLiD 录制器，保存局部关键帧点云、描述子、位姿图和时间戳。各会话使用独立目录，结束时正常退出节点，确保位姿图完整写入。原始 rosbag 或单独一张地图 PCD 都不能直接作为完整 session 输入。

两段数据的录制示例见 [Quickstart 第 2 节](docs/quickstart.md#2-unitree分别录制两个无单会话回环的-session)。

### 4. 选择多会话对齐与地图更新路线

- **SOLiD 对齐**：适合使用 SOLiD 描述子合并会话，各查询会话需与首个参考会话有重叠。见 [Quickstart 第 3 节](docs/quickstart.md#3-solid-session-与多会话对齐)。
- **LT-SLAM + Removert**：先对齐两个会话，再按需清理动态点、检测变化并生成更新地图。见 [Quickstart 第 8 节](docs/quickstart.md#8-lt-mapper锚点对齐与地图更新)。

两条路线可以使用同一批录制数据，分别写入新的输出目录。当前尚未自动串接 SOLiD 的共识初始化与 LT-SLAM 的锚点优化。

### 5. 按需进行 BA 或参考地图重定位

需要进一步改善点云几何一致性时，将 SOLiD 对齐轨迹与局部扫描转换为 BA 输入，再选择 HBA 或 BALM2，见 [Quickstart 第 5 节](docs/quickstart.md#5-将-solid-合并结果用于-hba--balm2)。

需要在已有地图中定位时，准备参考 PCD，使用 SuperLIO 重定位流程，见 [Quickstart 第 7 节](docs/quickstart.md#7-参考地图重定位)。

## 目录结构

```text
src/
  Location/
    SuperLIO/              LiDAR–IMU 前端与参考地图重定位
    SE3LIO/                SE(3) LiDAR–IMU 前端
    RPGO/                  在线回环与位姿图优化
  Descriptor/
    SC/                    Scan Context 核心与提取器
    SOLID/                 SOLiD 核心、录制与对齐工具
  Lifelong/
    LT-Mapper/             LT-SLAM 与 Removert
    glim/                  可选 GLIM 工程
  BA/
    HBA/                   分层 BA
    BALM/                  BALM2；BALM-old 不参与构建
config/solid/              工作区传感器与 session 录制配置
tools/                     依赖构建、数据转换与诊断工具
docs/                      使用指南与原理说明
colcon_defaults.yaml       工作区构建设置
```

目录名与 ROS 包名可不同，运行时使用上表中的包名。各项目内部的配置、launch 和源文件继续保留在对应目录中。

## 文档入口

- [Quickstart](docs/quickstart.md)：环境、构建、运行命令和完整示例。
- [LT-Mapper 工作区指南](docs/lt_mapper_lifelong.md)：会话格式、对齐配置和地图更新细节。
- [工具说明](tools/README.md)：依赖构建、数据转换与可视化工具。
- [回环与位姿图原理](docs/loop_pgo_path.md)、[重定位数学说明](docs/relocation_math.md)。
- [GLIM 合并实现说明](src/Lifelong/glim/docs/mapping_merge_pipeline.md)。
