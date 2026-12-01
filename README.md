# SuperLIO ROS 2：定位、回环、多会话与 BA

Ubuntu 22.04 / ROS 2 Humble 的 LiDAR–IMU 工作区。支持 SuperLIO、SE(3)-LIO 前端、RPGO 在线回环、SOLiD/LT-SLAM 离线会话对齐、Removert 地图更新及 HBA/BALM2 几何优化。

**先按用途选择流程，再启动节点。** 当前已完成目录迁移与 ROS 2 编译适配；SOLiD 的后端尚未融合到 RPGO / LT-Mapper，RPGO 和 LT-SLAM 也尚未提供统一的 SC/SOLiD 切换参数。

## 选择使用流程

| 需求 | 当前入口 | 说明 |
| --- | --- | --- |
| 只运行连续 LIO | `super_lio_slam lio.launch.py` | 按传感器选择配置 |
| 在线回环并保存优化地图 | LIO + `rpgo rpgo.launch.py` | 当前使用 Scan Context → fast_gicp → PCM/LM，亦可选 iSAM2 |
| SE3LIO + 在线回环 | `rpgo se3_lio.launch.py` | 默认 UrbanNav，组合启动前端和 RPGO |
| 录制以后可合并的 session | LIO + `solid_ros solid.launch.py` | 保存局部点云、SC/SOLiD 描述子、位姿图和时间戳 |
| 使用 SOLiD 合并 session | `solid_multi_session align.launch.py` | GICP → 变换共识 → 联合 LM；各查询会话需与首会话重叠 |
| 使用 LT-SLAM 合并 session | `ltslam run.launch.py` | 当前为双会话 SC/ICP + 锚点图优化 |
| 清理与更新长期地图 | `removert run_ltmapper.launch.py` | 消费对齐轨迹与局部扫描，执行动态清理和变化检测 |
| 合并后做几何 BA | `hba` / `balm2` | 保留局部关键帧点云及逐帧位姿 |
| 单独查看 SC 描述子 | `scancontext_ros2 scancontext_extract.launch.py` | 提取描述子并发布图像，不是 SLAM 后端 |

对应数据流：

```text
LiDAR + IMU → SuperLIO / SE3LIO → RPGO → 优化轨迹 / 优化 PCD

LiDAR + IMU → SuperLIO → SOLiD session 录制
                              ├→ SOLiD 对齐 → HBA / BALM2
                              └→ LT-SLAM 对齐 → Removert → 更新地图
```

SuperLIO 输出连续里程计与去畸变点云。RPGO 和 SOLiD 在线后端各自发布地图校正，同一次流程选择一个后端；回环校正不回写 SuperLIO 的 ESKF。

- [完整 Quickstart：在线建图、Unitree 录制、SOLiD 合并、BA、重定位](docs/quickstart.md)
- [LT-Mapper 使用：同一批 session 的锚点对齐与地图更新](docs/lt_mapper_lifelong.md)

## 环境与构建

本机依赖路径：

- ROS 2：`/opt/ros/humble`；Livox 驱动：`/home/ros/ros_ws/livox_ros/install`。
- GTSAM：`/usr/local/lib/cmake/GTSAM`，由 [colcon_defaults.yaml](colcon_defaults.yaml) 统一指定。
- PCL、Eigen、yaml-cpp、glog、gflags、OpenMP；LT-Mapper 另需 OpenCV，BALM2 另需 Ceres。
- TEASER++：独立安装到 `install/teaserpp`，用于 SuperLIO 参考地图重定位。

已有编译结果时，每个运行终端只需：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.bash
```

首次获取项目或删除 `install/` 后，在新终端执行：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
git submodule update --init --recursive
python3 tools/build_teaserpp.py --jobs 1
MAKEFLAGS=-j2 colcon build --executor sequential
source install/setup.bash
```

日常修改源码后，在已加载 ROS/Livox 环境的终端执行 `MAKEFLAGS=-j2 colcon build --executor sequential`。从旧目录布局迁移后，首次额外加 `--cmake-clean-cache`；已完成迁移构建的本机无需重复清理。

colcon 从 `src/` 自动发现包，不需要额外指定 RPGO 路径。默认设置统一 Release、symlink-install、GTSAM ABI 和运行时库路径；命令行 `--cmake-args` 会替换默认参数列表，修改时保留相关 ABI/RPATH 参数。源码文件夹名称与 ROS 包名不同，例如 `Location/SuperLIO` 对应 `super_lio_slam`。

## 先跑通一段：SE3LIO + RPGO / UrbanNav

本机数据：`/home/ros/dataset/urbannav/2020-03-14-16-45-35`。下面命令使用已编译的 Velodyne 前端和现有 UrbanNav 配置；其他传感器需换用对应配置及外参。

终端 1，加载公共环境后启动：

```bash
OUT="$PWD/maps/se3_rpgo_$(date +%Y%m%d_%H%M%S)"
ros2 launch rpgo se3_lio.launch.py \
  use_sim_time:=true rviz:=true \
  save_map_path:="$OUT/optimized_map.pcd"
```

终端 2，同样加载公共环境，看到 `Loop backend ready` 后播放：

```bash
ros2 bag play /home/ros/dataset/urbannav/2020-03-14-16-45-35 \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

观察 `/lio_slam/map` 和 `/lio_slam/path`。播放结束、队列处理完成后，在终端 1 正常 Ctrl-C，地图保存到其打印的 `$OUT/optimized_map.pcd`。也可在运行期间另开已加载环境的终端手动保存：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

此 PCD 用于查看或参考地图重定位。需要多会话对齐或 BA 时，按 [Quickstart 第 2 节](docs/quickstart.md#2-unitree分别录制两个无单会话回环的-session) 录制保留局部关键帧的 session，不能仅保留完整 PCD。

## 两种会话合并怎样选择

| 项目 | SOLiD 多会话 | LT-SLAM + Removert |
| --- | --- | --- |
| 输入 | `Scans/`、`SOLiDs/`、g2o、时间戳 | 对齐用 `Scans/`、`SCDs/`、g2o；更新地图另用对齐位姿 |
| 检索与验证 | SOLiD + yaw 初值 + GICP | Scan Context + ICP |
| 对齐 | 会话变换共识初始化，公共坐标系关键帧 LM | 会话锚点与局部关键帧联合优化，可补充 RS 约束 |
| 当前规模 | 多会话直接匹配首个参考会话 | 一个 central/query 会话对 |
| 输出 | KITTI/TUM 轨迹、匹配 CSV、`/solid_ms/map` | 局部/公共坐标系轨迹；Removert 输出更新地图 PCD |
| 动态与变化处理 | 不包含 | Removert 独立阶段提供 |

SOLiD 录制器同时生成 `SOLiDs/` 与兼容的 `SCDs/`，同一份完整 session 可分别交给两种对齐工具比较，输出请使用不同的新目录。两种图模型尚未合成一条流程；当前不存在“SOLiD 共识初始化后自动接 LT-SLAM”的启动入口。

HBA 会原地更新其输入 `pose.json`；转换工具保留 `pose_initial.json`。BALM2 当前真实数据入口发布优化结果，尚未自动保存优化位姿或完整 PCD。具体转换、启动与输出见 [Quickstart 第 5 节](docs/quickstart.md#5-将-solid-合并结果用于-hba--balm2)。

## 目录与包名

```text
src/
  Location/
    SuperLIO/              super_lio_slam
    SE3LIO/                se3_lio（ROS 包在 ros/）
    RPGO/                  rpgo
  Descriptor/
    SC/                    scancontext_ros2
    SOLID/                 solid_ros、solid_multi_session
  Lifelong/
    LT-Mapper/             ltslam、removert
    glim/                  glim，默认 COLCON_IGNORE 排除
  BA/
    HBA/                   hba
    BALM/                  balm2；BALM-old 排除
config/solid/              工作区 Unitree / UrbanNav 录制配置
tools/                     依赖构建、观测可视化、数据转换
docs/                      使用说明与数学推导
```

GLIM 已位于 `src/Lifelong/glim`，仍为可选工程。根目录 `tools/lio2glim.py` 当前还按旧 `src/glim` 定位源码，使用该转换路线前需先适配定位路径；默认 10 包构建和上述流程不依赖 GLIM。

## 验证与进一步阅读

目录迁移后，默认 10 个 ROS 2 包编译通过；RPGO 6 项、SE3LIO 2 项、SuperLIO 8 项 CTest 通过，LT-Mapper 合成数据集成检查通过。这些检查覆盖构建、接口与执行路径，不代表真实数据精度评估。

在已加载工作区环境的终端可复查：

```bash
colcon list
ctest --test-dir build/rpgo --output-on-failure
ctest --test-dir build/se3_lio --output-on-failure
ctest --test-dir build/super_lio_slam --output-on-failure
python3 src/Lifelong/LT-Mapper/test/smoke_test.py
```

- [SuperLIO 参数与话题](src/Location/SuperLIO/README.md)
- [RPGO 输入契约、配准与图优化](src/Location/RPGO/README.md)
- [SOLiD ROS 2 接口](src/Descriptor/SOLID/README.md)
- [LT-Mapper 工作区指南](docs/lt_mapper_lifelong.md)
- [工具与数据格式](tools/README.md)
- [HBA](src/BA/HBA/README.md) / [BALM2](src/BA/BALM/README.md)
- [回环与位姿图理论](docs/loop_pgo_path.md) / [重定位数学说明](docs/relocation_math.md)
- [GLIM 合并实现说明](src/Lifelong/glim/docs/mapping_merge_pipeline.md)
