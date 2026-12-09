# SuperLIO 前端与参考地图重定位

ROS 2 Humble 的 LiDAR/IMU 实时定位建图与参考地图重定位。回环的算法、头文件、源文件、ROS 节点、消息、配置和测试已全部迁入独立的 [RPGO 包](../../RPGO/README.md)。

局部体素地图发布到 `/lio/local_map`，有订阅时以约 1 Hz 更新。在线回环输入仍使用 `/lio/odom` 与逐帧去畸变点云。

## 模块

- `src/lio/super_lio.cpp`：IMU 传播、去畸变、固定/自适应采样、点到面迭代 ESKF 与地图更新。
- `src/lio/ESKF.cpp`：18 维状态和协方差、预测与观测更新。
- `src/lio/super_lio_reloc.cpp`：局部地图初始化、异步参考地图配准、状态及协方差坐标变换、参考地图跟踪。
- `src/lio/TeaserCoarseRegistration.cpp` / `RelocationRegistration.cpp` 支持参考地图 TEASER++ 与 KISS-Matcher 粗配准，KISS-Matcher 和 small_gicp 精配准复用 RPGO 接口。
- `src/ros/ROSWrapper.cpp`：传感器输入、标准点云/里程计输出、TF 和诊断。

这里不再维护回环关键帧、Scan Context 检索、位姿图或回环工作线程。RPGO 不回写 SuperLIO 的滤波状态。

## 构建与运行

在仓库内启动 Bash，先将 `LIVOX_INSTALL` 设为 Livox 驱动的安装目录，例如 `export LIVOX_INSTALL="/path/to/livox/install"`。首次构建时准备工作区根目录下的 TEASER++ 子模块。 [第三方依赖](../../../thirdparty/README.md)

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${LIVOX_INSTALL:?请先设置 Livox 驱动的 install 目录}/setup.bash"
git submodule update --init -- thirdparty/teaserpp
python3 tools/build_teaserpp.py --jobs 2
colcon build --executor sequential --packages-select super_lio_slam
source "$WS_DIR/install/setup.bash"
```

选择与雷达、IMU 和外参匹配的 YAML。在节点终端启动前端。

```bash
SENSOR_CONFIG="/path/to/sensor.yaml"
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$SENSOR_CONFIG" use_sim_time:=true rviz:=true
```

在另一个已加载同一工作区的终端回放 ROS 2 bag。

```bash
BAG_DIR="/path/to/rosbag2_directory"
ros2 bag play "$BAG_DIR" --clock
```

接实时传感器时设 `use_sim_time:=false`。回环配置和运行见 [RPGO](../../RPGO/README.md)。算法与数据流见 [前端和回环实现](../../../docs/1.lio_loop_rpgo.md)。 `downsample_mode` 可用 `fixed` 或 `adaptive`。

Unitree L1 使用 `config/common/unitree_l1.yaml`，UrbanNav 使用 `config/common/urbannav.yaml`。联用 RPGO 时，在前端设置 `rviz:=false`，由 RPGO 打开 `superlio.rviz`。 [Unitree 示例](../../../docs/quickstart.md#二unitree-四阶段流程) · [UrbanNav 示例](../../../docs/quickstart.md#三urbannav-在线回环与地图保存)

## 输入输出

传感器配置支持 Livox、Velodyne、Robosense、Unitree 等。点云逐点时间、IMU 同步和 LiDAR/IMU 外参应正确。启动需短暂静止或低动态初始化。

- `/lio/odom`：扫描更新后的连续位姿。
- `/lio/imu/odom`：IMU 预测位姿。
- `/lio/cloud_world`：里程计世界系当前扫描，可直接接 RPGO 的 `cloud_coordinates=odom` 输入。
- `/lio/cloud_world_dense`：启用 dense 输出时的完整去畸变扫描。
- `/lio/observation/points`、`/lio/observation/metrics`：点到面残差和观测统计。
- `/lio/observation/count`：每次 ESKF 增量求解所采用的观测数，类型 `super_lio_slam/msg/ObservationCount`。

前端 TF 为 `world → imu`。回环后端独立发布 `map → world`。点云、位姿和 TF 保留传感器时间，重播到过去或更换会话时重启节点。

## 实时查看每次增量的观测数

正常启动 SuperLIO 后，另开终端运行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source install/setup.sh
ros2 run super_lio_slam plot_observation_count.py --history 2000 --refresh-ms 100
# 查看原始消息：
ros2 topic echo /lio/observation/count
```

蓝线为实际参与求解的点到面标量残差数，灰色虚线为降采样后的输入点数。横轴按收到的每次增量递增，同一扫描内的多次迭代分别保留；标题显示扫描时间、扫描序号和迭代序号。窗口保留最近 `--history` 个样本，GUI 刷新频率不改变 ROS 接收频率。

计数在每轮线程归并完成、ESKF 计算增量之前发布，包含零观测的实际迭代；它排除了未通过平面/残差检查的点和 IMU 先验。初始化阶段、空扫描没有执行观测增量求解时不发布。提前收敛后不补发剩余迭代。`scan_id` 从 1 开始，`iteration` 在每次扫描内从 1 开始，`header.stamp` 为扫描结束的传感器时间。仅订阅此话题不会开启完整残差点云复制。

脚本依赖 `rclpy`、matplotlib 和桌面图形环境，可通过 `sudo apt install python3-matplotlib python3-tk` 安装绘图库和 Tk 后端。也可以从源码运行 `/usr/bin/python3 src/Location/SuperLIO/scripts/plot_observation_count.py`，其他参数见 `--help`。

## 已有地图重定位

```bash
SENSOR_CONFIG="/path/to/sensor.yaml"
REFERENCE_MAP="/path/to/reference_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" \
  map_path:="$REFERENCE_MAP" use_sim_time:=true rviz:=true
```

固定局部 S 系累积地图快照先执行粗配准，再经 small_gicp 精配准对齐参考地图。验收后将最新状态、速度、重力、协方差和预测缓存统一变换，随后默认跟踪参考地图。`coarse_registration_method` 默认是 `teaserpp`，也可在重定位 YAML 或 launch 参数中选择 `kiss_matcher`。

使用 KISS-Matcher 可运行以下命令。首次构建加入该选项，工作区 `colcon.meta` 也已启用它。

```bash
export WS="$(git rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
colcon build --packages-select rpgo super_lio_slam --executor sequential \
  --cmake-args -DRPGO_WITH_KISS_MATCHER=ON
source "$WS/install/setup.bash"
export SENSOR_CONFIG="/absolute/path/to/sensor.yaml"
export RELOCATION_CONFIG="$WS/src/Location/SuperLIO/config/relocation/relocation.yaml"
export REFERENCE_MAP="/absolute/path/to/reference_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" relocation_config:="$RELOCATION_CONFIG" \
  map_path:="$REFERENCE_MAP" coarse_registration_method:=kiss_matcher \
  use_sim_time:=true rviz:=true
```

`kiss_matcher_voxel_size_m` 默认 `0.5` 米，控制 KISS-Matcher 内部采样尺度和特征邻域。`kiss_matcher_max_correspondences` 默认 `1000`，限制特征对应点数量。增大对应点上限会增加计算量。两种粗配准共用 `coarse_min_inliers`、`coarse_min_inlier_ratio`、`coarse_max_inlier_rmse_m` 和后续 GICP 质量验收。选择 `teaserpp` 时需要 `SUPERLIO_WITH_TEASER=ON`。

精配准默认使用 small_gicp 的 CPU GICP。可在 `config/relocation/relocation.yaml` 选择 `gicp`、`gicp_st` 或 `vgicp`，并调整线程数和 VGICP 体素尺寸。

默认状态流程为 `WAITING_FOR_IMU_ORIENTATION → LOCAL_TRACKING → WORLD_MAP_TRACKING`，通过 `/lio/relocation/status` 发布。收到有效 IMU 姿态即可启动局部建图。可通过配置或 `/initialpose` 提供地图位姿先验。

重定位前，RViz 显示黄色局部地图、当前扫描和局部轨迹，默认视角使用 `world`，启动时即可显示参考地图。成功接管参考地图后，局部预览清除，显示参考地图和校正后的轨迹，场景文字、终端 `Relocation succeeded: method=kiss_matcher` 与 `WORLD_MAP_TRACKING` 状态标绿。启动时的 `Relocation coarse profile` 用于确认配置，最终成功以接管日志为准。

当前 YAML 将 `relocation.visualize_reference_before_alignment` 设为 `true`，支持提前显示参考地图并使用 RViz 的初始位姿工具。参考地图按 Transient Local QoS 发布，晚打开 RViz 也能收到。

[重定位实现](../../../docs/5.relocation.md)及[协方差推导](../../../docs/relocation_math.md)；[完整运行流程](../../../docs/quickstart.md)。

<a id="parameters"></a>
## 执行入口与参数说明

执行命令见上方“构建与运行”和“已有地图重定位”。通用入口为
`ros2 launch super_lio_slam lio.launch.py sensor_config:=<传感器YAML>`；
参考地图定位使用 `relocation.launch.py`。Launch 非空覆盖项优先于对应 YAML。

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `sensor_config` | `config/common/robosense_airy.yaml` | 点云、IMU、外参及滤波器配置 |
| `downsample_mode` | 空 | 沿用 YAML；或指定 `fixed` / `adaptive` 采样模式 |
| `use_sim_time` | `false` | 使用 `/clock`；回放 bag 时配合 `--clock` |
| `rviz` | LIO `false`，重定位 `true` | 是否打开 RViz |
| `log_level` | `info` | 节点日志级别 |
| `relocation_config` | `config/relocation/relocation.yaml` | 重定位入口的配准参数文件 |
| `coarse_registration_method` | 空值，使用重定位 YAML | 可选 `teaserpp`、`kiss_matcher` |
| `map_path` | 空 | 重定位入口覆盖参考 PCD 路径；空值沿用配置 |
| `rviz_config` / `rviz_log_level` | `relocation.rviz` / `warn` | 重定位窗口的配置路径与日志级别 |

常用 YAML 字段见 [Unitree 配置](config/common/unitree_l1.yaml)：

| YAML 参数 | 含义 |
| --- | --- |
| `lio.ros.lidar_topic` / `lio.ros.imu_topic` | 输入点云和 IMU 话题 |
| `lio.sensor.lidar_type` / `lio.sensor.scan_line` | 传感器读取器编号及线数，按实际雷达选择 |
| `lio.sensor.timestamp_unit` | 点时间单位；Unitree 配置中 `0` 表示秒 |
| `lio.sensor.blind` / `lio.sensor.maxrange` | 最近、最远有效距离，米 |
| `lio.sensor.filter_rate` | 点过滤间隔 |
| `lio.downsample.mode` | `fixed` 固定尺度或 `adaptive` 自适应采样 |
| `lio.sensor.enable_downsample` / `lio.sensor.voxel_fliter_size` | 是否启用扫描采样及体素尺寸，米；保留源码字段拼写 |
| `lio.extrinsic.lidar_imu` | LiDAR 到 IMU 的外参：`[tx,ty,tz,R11,...,R33]`，米，旋转行优先 |
| `lio.hash_map.vox_resolution` | 局部地图体素尺寸，米 |
| `lio.kf.kf_max_iterations` / `lio.kf.kf_quit_eps` | ESKF 最大迭代数及停止阈值 |
| `lio.output.dense` | 是否发布完整去畸变扫描 |

[重定位 YAML](config/relocation/relocation.yaml) 中，`relocation.use_initial_pose`
决定是否使用先验，`lio.relocation.init_pose` 为 `[x,y,z,roll,pitch,yaw]`，米/度；
`relocation.reference_map_voxel_size_m` 是参考地图加载采样尺寸，`0` 关闭；
`relocation.map_crop_radius_m` 是有先验时的裁剪半径，米，`0` 关闭。
配准算法、线程和设备参数见 [RPGO 参数说明](../../RPGO/README.md#parameters)。
观测数绘图的 `--topic` 指定消息话题，`--history` 保留最近样本数，
`--refresh-ms` 为界面刷新间隔（毫秒），不改变消息接收频率。

### 移动片段使用已有 IMU 姿态启动

重定位默认使用 `imu_orientation` 模式，可从 UrbanNav 的 `session-2` 等移动片段直接启动。UrbanNav 的 `/imu/data` 提供融合姿态。消息四元数必须有效，`orientation_covariance[0]` 应非负，姿态应把 IMU 机体系转到 Z 轴向上的坐标系。首帧采用距离扫描结束不超过 0.1 秒的 IMU 姿态，后续使用原有 IMU 传播、LiDAR 观测和 KISS-Matcher/GICP 重定位流程。

```bash
export WS=/home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export SUPERLIO_WARN_MISSING_TIME=0
export SENSOR_CONFIG="$WS/src/Location/SuperLIO/config/common/urbannav.yaml"
export RELOCATION_CONFIG="$WS/src/Location/SuperLIO/config/relocation/relocation.yaml"
export REFERENCE_MAP="$WS/maps/urbannav/se3_teaser/optimized_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" relocation_config:="$RELOCATION_CONFIG" \
  map_path:="$REFERENCE_MAP" coarse_registration_method:=kiss_matcher \
  use_sim_time:=true rviz:=true
```

此模式的零偏和初速度从 `relocation.initial_gyro_bias_rad_s`、`relocation.initial_accel_bias_m_s2`、`relocation.initial_velocity_local_m_s` 读取，默认零值。初速度在局部 S 系，零偏在 IMU 系。已知标定和初速度时应填写实际值，运动中启动的精度受这些初值影响。参考地图重力对齐提供目标坐标系的重力方向，当前 IMU 姿态由消息提供。

没有有效姿态消息时，默认模式显示 `WAITING_FOR_IMU_ORIENTATION`。加载有效初值后进入 `LOCAL_TRACKING`。显式选择 `stationary` 时可使用静止样本估计姿态与陀螺仪零偏。
