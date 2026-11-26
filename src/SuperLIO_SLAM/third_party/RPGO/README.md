# RPGO

独立的松耦合回环与位姿图优化库。核心依赖 Eigen、PCL、fast_gicp、Scan Context 和 GTSAM；不依赖 ROS、SuperLIO、IMU 状态或前端内部地图。ROS 2 适配层是同名的独立 `rpgo` 包。

## 目录与职责

```text
RPGO/
  include/rpgo/       通用 C++ API：Backend、Registration、MapWriter
  src/               Scan Context 检索、fast_gicp 配准、iSAM2、子图与地图导出
  ros2/include/      ROS 节点头文件
  ros2/src/          标准话题/关键帧输入、时间同步、TF、可视化、保存服务
  ros2/msg/          RPGO 自己的 KeyFrame 消息
  ros2/launch/       rpgo.launch.py；可选 superlio.launch.py 组合入口
  config/            后端、室内/室外配准与适配参数
  test/              无 ROS 的集成测试
  ros2/test/         ROS 回归及通用 LIO 输入测试
  examples/          独立 find_package(rpgo) 外部 LIO 消费示例
```

源码仅位于 `src/SuperLIO_SLAM/third_party/RPGO`，不使用工作区软链接。由于 RPGO 嵌套在 SuperLIO 包中，构建时通过 `--base-paths src src/SuperLIO_SLAM/third_party/RPGO` 显式发现它。该入口避免扫描供应商自带的 ROS 工程，不需要在上游 Git 子模块中添加 `COLCON_IGNORE`。

## 算法与设备

| registration_algorithm | CPU | CUDA/GPU |
|---|---|---|
| gicp | FastGICP，默认 | 不支持 |
| gicp_st | FastGICPSingleThread | 不支持 |
| vgicp | FastVGICP | FastVGICPCuda |
| ndt | 不支持 | NDTCuda |

`registration_device` 默认 `cpu`，GPU 使用 `cuda` 或别名 `gpu`。`registration_num_threads` 控制 CPU 并行度；`registration_voxel_resolution_m` 控制 VGICP/NDT 内部体素，与点云预降采样大小独立。所有后端共用覆盖率、MSE、修正幅度和几何退化检查。

编译参数 `RPGO_WITH_CUDA=AUTO` 默认自动检测 **Linux nvcc、CUDA toolkit 和 nvbio**。缺少编译环境时正常生成 CPU 版本；`OFF` 强制 CPU 版本，`ON` 要求 CUDA 条件齐全，否则明确报错。是否启用编译不取决于构建机器当前是否接有 GPU，运行时仍默认 CPU。GPU 模式启动时通过 CUDA runtime 查询设备；未编入 CUDA、没有可用 GPU 或组合不受支持时明确拒绝，不静默更换算法。

启动日志显示 CPU 线程数、CUDA 编译状态、可用 GPU 数和实际算法/设备。本项目使用 fast_gicp 上游源码，不修改供应商算法。

## 构建

工作区已安装 GTSAM、PCL 和 Livox 驱动的情况下：

```bash
cd /home/ros/rosws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.bash
source /home/ros/rosws/livox_ros_ws/install/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
MAKEFLAGS=-j2 colcon build --base-paths src src/SuperLIO_SLAM/third_party/RPGO --symlink-install --executor sequential \
  --packages-up-to super_lio_slam \
  --cmake-args -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM \
  -DRPGO_WITH_CUDA=AUTO -DRPGO_BUILD_TESTING=ON -DBUILD_TESTING=ON
source install/setup.bash
```

只构建独立后端：`colcon build --base-paths src src/SuperLIO_SLAM/third_party/RPGO --packages-select rpgo --cmake-args -DRPGO_WITH_CUDA=AUTO`。SuperLIO 的重定位另需已安装的 TEASER++，只构建 RPGO 不需要 Livox 或 TEASER++。

GPU 构建依赖缺失时，可在 fast_gicp 仓库中执行 `git submodule update --init thirdparty/nvbio`。CUDA toolkit 与宿主编译器应互相兼容；架构可用 `-DCMAKE_CUDA_ARCHITECTURES=89` 显式指定。WSL 使用 Linux CUDA toolkit，而不是 Windows PATH 中的 nvcc.exe。

纯 C++ 构建与安装（无需 source ROS）：

```bash
cmake -S src/SuperLIO_SLAM/third_party/RPGO -B build/rpgo_standalone \
  -DCMAKE_BUILD_TYPE=Release -DRPGO_BUILD_ROS2=OFF -DRPGO_WITH_CUDA=AUTO \
  -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM
cmake --build build/rpgo_standalone --parallel 2
ctest --test-dir build/rpgo_standalone --output-on-failure
cmake --install build/rpgo_standalone --prefix "$PWD/install/rpgo_standalone"
cmake -S src/SuperLIO_SLAM/third_party/RPGO/examples -B build/rpgo_consumer \
  -DCMAKE_PREFIX_PATH="$PWD/install/rpgo_standalone"
cmake --build build/rpgo_consumer --parallel 2
```

## 连接 SuperLIO 或其他 LIO

先启动所选 LIO。SuperLIO 示例：

```bash
ros2 launch super_lio_slam vlp32.launch.py rviz:=true
# 另一个终端，仅启动独立 RPGO 后端，运行默认 CPU：
ros2 launch rpgo rpgo.launch.py
# CPU VGICP：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cpu
# CUDA VGICP（需编译及运行设备支持）：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cuda
```

也可用 `ros2 launch rpgo superlio.launch.py` 一次启动 SuperLIO 与 RPGO。SuperLIO 各传感器 launch 现在只启动前端；不再在前端产生回环关键帧，也不向 ESKF 回写 PGO 校正。

接其他 LIO 时配置自己的话题和坐标系，例如：

```bash
ros2 launch rpgo rpgo.launch.py \
  cloud_topic:=/my_lio/cloud_registered odom_topic:=/my_lio/odom \
  cloud_coordinates:=odom odom_frame_id:=odom body_frame_id:=base_link
```

输入契约：

- `nav_msgs/Odometry` 为连续、未受 RPGO 校正反馈的 `T_odom_body`；header/child frame 必须与配置匹配。
- `PointCloud2` 已完成运动去畸变；时间戳对应这片点云采用的参考时刻。
- `cloud_coordinates=body`：点云已经在配置的机体系。
- `cloud_coordinates=odom`：点云在里程计世界系；适配层按同一时刻位姿逆变换回机体系。
- `cloud_coordinates=sensor`：点云在 sensor_frame_id；须在 adapter YAML 中设置真实的 `body_from_sensor=[x,y,z,roll,pitch,yaw]`，单位米/度。
- 相同时间直接使用位姿，否则用相邻里程计样本插值平移和四元数。两侧时间差须各自不超过 sync_tolerance_s；不外推。不接受时间倒退，重播/换会话时重启节点。
- 关键帧按位移、转角或时间间隔触发。回环后端无需前端提供专用消息。

若外部程序已有关键帧，也可使用 `input_mode:=keyframes`，发布 `rpgo/msg/KeyFrame` 到 `/rpgo/keyframe_input`，或直接调用 C++ API。

C++ 接口：

```cpp
rpgo::Backend backend(settings, callbacks);
rpgo::Keyframe frame;
frame.id = external_id;
frame.stamp_ns = sensor_time_ns;
frame.odom_from_body = T_odom_body;
frame.cloud = deskewed_body_cloud;
auto result = backend.ingest(frame);
backend.wait();
auto state = backend.snapshot(); // 优化轨迹、回环边、T_map_odom
backend.saveMap("optimized.pcd", 0.2);
```

库会复制/过滤输入点云，任务使用不可变快照；输入 ID 允许有间断，但必须严格递增。关键帧始终入图，排队过载仅淘汰旧检测任务。异步配准得到 `T_historical_current`，只向既有节点加边；迟到回环按最新图节点计算当前校正。停止生产者后再 wait/save/destroy。更新回调可调用 snapshot，但不能重入 ingest/wait 或销毁后端；日志回调可能从不同线程调用。

`examples` 可读取任意 LIO 导出的清单，逐行格式为 `id stamp_ns tx ty tz qx qy qz qw body_cloud.pcd`；输出合并优化地图。

## 输出与保存

沿用 `/lio_slam/odom`、`/lio_slam/path`、`/lio_slam/map`、`/lio_slam/loop_markers`。`/lio_slam/keyframe` 由 RPGO 发布已接收关键帧，类型改为 `rpgo/msg/KeyFrame`，可供 GLIM 导出工具录制。

TF 为 `map_frame_id → odom_frame_id → body_frame_id`；前端负责后一段。PGO 校正仅通过第一段和优化输出体现，前端状态连续。TF 时间来自输入数据，不以墙钟推进。

```bash
ros2 launch rpgo rpgo.launch.py save_map_path:=/tmp/reference_map.pcd save_map_on_shutdown:=true
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

先停止输入再调用保存服务。保存等待配准队列完成，使用全部保留关键帧，不受可视化帧数上限影响。正常退出可自动保存；导出采用完整写入后原子替换。

## 验证记录

见 [拆分验证记录](docs/validation.md)。
