# SuperLIO 前端与参考地图重定位

ROS 2 Humble 的 LiDAR/IMU 实时定位建图与参考地图重定位。回环的算法、头文件、源文件、ROS 节点、消息、配置和测试已全部迁入独立的 [RPGO 包](../../RPGO/README.md)。

局部体素地图发布到 `/lio/local_map`，有订阅时以约 1 Hz 更新。在线回环输入仍使用 `/lio/odom` 与逐帧去畸变点云。

## 模块

- `src/lio/super_lio.cpp`：IMU 传播、去畸变、固定/自适应采样、点到面迭代 ESKF 与地图更新。
- `src/lio/ESKF.cpp`：18 维状态和协方差、预测与观测更新。
- `src/lio/super_lio_reloc.cpp`：局部地图初始化、异步参考地图配准、状态及协方差坐标变换、参考地图跟踪。
- `src/lio/TeaserCoarseRegistration.cpp` / `RelocationRegistration.cpp`：参考地图 FPFH/TEASER++ 粗配准；精配准复用 RPGO 的 fast_gicp 接口。
- `src/ros/ROSWrapper.cpp`：传感器输入、标准点云/里程计输出、TF 和诊断。

这里不再维护回环关键帧、Scan Context 检索、位姿图或回环工作线程。RPGO 不回写 SuperLIO 的滤波状态。

## 构建与运行

先加载 ROS 与 Livox 驱动，再从工作区构建依赖：

```bash
colcon build --symlink-install --executor sequential --packages-up-to super_lio_slam \
  --cmake-args -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM -DRPGO_WITH_CUDA=AUTO \
  -DSUPERLIO_WITH_TEASER=ON -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch super_lio_slam vlp32.launch.py rviz:=true
```

各传感器入口只启动 SuperLIO 前端。需要回环时另启 `ros2 launch rpgo rpgo.launch.py`，或使用 RPGO 的 `superlio.launch.py` 组合入口。旧的 `enable_loop_backend`、`publish_keyframes`、`slam_config` 参数已移除；回环参数归 RPGO 管理。

`downsample_mode:=fixed`（默认）和 `downsample_mode:=adaptive` 均支持。自适应采用场景尺度与 PD 控制，观测和入图使用不同分辨率。LIO 和重定位均只使用点到面观测。

配置保留 `config/common/`（传感器、前端）和 `config/relocation/`（重定位）；回环配置位于RPGO 的 `../../RPGO/config/`。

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
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.sh
ros2 run super_lio_slam plot_observation_count.py --history 2000 --refresh-ms 100
# 查看原始消息：
ros2 topic echo /lio/observation/count
```

蓝线为实际参与求解的点到面标量残差数，灰色虚线为降采样后的输入点数。横轴按收到的每次增量递增，同一扫描内的多次迭代分别保留；标题显示扫描时间、扫描序号和迭代序号。窗口保留最近 `--history` 个样本，GUI 刷新频率不改变 ROS 接收频率。

计数在每轮线程归并完成、ESKF 计算增量之前发布，包含零观测的实际迭代；它排除了未通过平面/残差检查的点和 IMU 先验。初始化阶段、空扫描没有执行观测增量求解时不发布。提前收敛后不补发剩余迭代。`scan_id` 从 1 开始，`iteration` 在每次扫描内从 1 开始，`header.stamp` 为扫描结束的传感器时间。仅订阅此话题不会开启完整残差点云复制。

脚本依赖 `rclpy`、matplotlib 和桌面图形环境，可通过 `sudo apt install python3-matplotlib python3-tk` 安装绘图库和 Tk 后端。也可以从源码运行 `/usr/bin/python3 tools/plot_observation_count.py`，其他参数见 `--help`。

## 已有地图重定位

```bash
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:=/home/ros/rosws/SuperLIO_GLIM_ROS2/src/Location/SuperLIO/config/common/vlp32.yaml \
  map_path:=/absolute/path/reference_map.pcd rviz:=true
```

需要 `SUPERLIO_WITH_TEASER=ON`。固定局部 S 系累积地图快照经 FPFH/TEASER++/fast_gicp 对齐参考地图；验收后将最新状态、速度、重力、协方差和预测缓存统一变换，随后默认仅跟踪参考地图。

精配准默认 CPU FastGICP；`config/relocation/relocation.yaml` 同样可配置 `registration_algorithm`、`registration_device`、`registration_num_threads` 和 `registration_voxel_resolution_m`。合法组合与硬件检查见 RPGO README。

状态话题 `/lio/relocation/status`：`WAITING_FOR_STATIONARY_IMU → LOCAL_TRACKING → WORLD_MAP_TRACKING`。可通过配置或 `/initialpose` 提供先验；无先验时尝试全局配准，但不保证找到唯一正确位置。

[重定位坐标与协方差推导](../../../docs/relocation_math.md)；[完整运行流程](../../../docs/quickstart.md)。
