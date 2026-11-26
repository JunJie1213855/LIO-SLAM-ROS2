# Quickstart

项目现分为独立 SuperLIO 前端、RPGO 回环后端和 GLIM。RPGO 源码位于 `src/SuperLIO_SLAM/third_party/RPGO`。构建时显式指定嵌套的 RPGO 包路径，见下方命令。

## 0. 环境与构建

```bash
cd /home/ros/rosws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.bash
source /home/ros/rosws/livox_ros_ws/install/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
MAKEFLAGS=-j2 colcon build --base-paths src src/SuperLIO_SLAM/third_party/RPGO --symlink-install --executor sequential \
  --packages-up-to super_lio_slam --cmake-args \
  -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM -DRPGO_WITH_CUDA=AUTO \
  -DSUPERLIO_WITH_TEASER=ON -DBUILD_TESTING=ON
source install/setup.bash
export BAG=/home/ros/dataset/urbannav/2020-03-14-16-45-35
export OUT="$PWD/maps"
mkdir -p "$OUT"
```

参考地图重定位需要已安装的 TEASER++。安装助手为 `python3 tools/build_teaserpp.py --jobs 1`。仅运行 RPGO 可单独构建 `--packages-select rpgo`，不需要 SuperLIO/Livox/TEASER++。GLIM 多会话工具需另外构建 `glim` 包。

`RPGO_WITH_CUDA=AUTO` 默认检测 Linux CUDA 编译环境，缺失时正常构建 CPU 版本；运行仍默认 CPU。强制无 CUDA 构建用 `OFF`。各终端都需 source 对应工作区环境。

## 1. 纯前端建图定位

```bash
ros2 launch super_lio_slam vlp32.launch.py rviz:=true
# 另一个终端：
ros2 bag play "$BAG" --topics /velodyne_points /imu/data --rate 0.5
```

各传感器 launch 现在只启动 LIO，不再包含回环。可选择 `Livox_mid360.launch.py`、`robosense_airy.launch.py`、`unitree_slam.launch.py` 等。自适应采样加 `downsample_mode:=adaptive`。需要仿真时间时，各节点加 `use_sim_time:=true`，播放器加 `--clock`；重播到过去或更换会话时重启算法。

WSL 回放建议先过滤到点云和 IMU，避免图像/GPS 等无关数据占用。仍有 DDS 大包延迟时，参考 `src/SuperLIO_SLAM/config/common/cyclonedds_wsl.xml`，所有相关进程使用一致的中间件、domain 和配置。经 `/mnt/*` 读取大 bag 的速度问题应单独与 WSL 本地文件对比。

## 2. 独立 RPGO 回环

在前端与播放器之外的终端执行：

```bash
ros2 launch rpgo rpgo.launch.py \
  registration_config:="$PWD/src/SuperLIO_SLAM/third_party/RPGO/config/loop_outdoor_gicp.yaml"
```

默认订阅 `/lio/cloud_world` 和 `/lio/odom`，将里程计世界系点云按同一时刻位姿变回机体系，在后端选关键帧，再执行 Scan Context → fast_gicp → iSAM2。支持任意满足输入契约的 LIO，话题与坐标系均可配置。

```bash
# CPU 多线程 GICP（默认）：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=gicp registration_device:=cpu
# CPU VGICP：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cpu
# GPU VGICP：
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp registration_device:=cuda
```

支持矩阵、点云坐标/外参、时间插值和 C++ 接口见 [RPGO README](../src/SuperLIO_SLAM/third_party/RPGO/README.md)。回环不重置前端 ESKF；TF 为 `map → world → imu`。候选仍默认按时间差 >30 秒、原始里程计距离 ≤15 米筛选。

也可使用组合入口 `ros2 launch rpgo superlio.launch.py`。旧的 `ros2 launch super_lio_slam slam.launch.py` / `loop_backend.launch.py` 已迁出；SuperLIO 的 `enable_loop_backend`、`publish_keyframes`、`slam_config` 参数不再使用，RPGO 使用 `backend_config`。

## 3. 保存优化地图

在启动 RPGO 时设置：

```bash
ros2 launch rpgo rpgo.launch.py \
  save_map_path:="$OUT/reference_map.pcd" \
  save_map_voxel_size:=0.2 save_map_on_shutdown:=true
```

停止输入，等待关键帧被接收后调用：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

服务会等待配准任务结束，并以最新优化位姿保存全部保留关键帧。显示范围限制不截断保存地图；体素大小为 0 时逐点流式写入。正常退出可自动保存。

只运行前端时，使用传感器 YAML 的 `lio.map.save_map`、`lio.map.save_map_dir`、`lio.map.map_name` 保存未受 PGO 校正的地图。

## 4. 参考地图重定位

停止建图与回环节点后执行：

```bash
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$PWD/src/SuperLIO_SLAM/config/common/vlp32.yaml" \
  map_path:="$OUT/reference_map.pcd" rviz:=true
# 另一个终端：
ros2 bag play "$BAG" --topics /velodyne_points /imu/data --rate 0.5
```

先短暂静止完成 IMU 初始化；固定局部系中的累积地图经 FPFH/TEASER++/fast_gicp 配准验收后，变换最新状态和协方差，再跟踪参考地图。

```bash
ros2 topic echo /lio/relocation/status --qos-durability transient_local --qos-reliability reliable
```

状态依次为 `WAITING_FOR_STATIONARY_IMU → LOCAL_TRACKING → WORLD_MAP_TRACKING`。重定位默认不修改参考地图。初始位姿、地图裁剪和配准配置见 `config/relocation/relocation.yaml`；数学推导见 [重定位说明](relocation_math.md)。

## 5. GLIM 多会话合并

每个会话分别运行前端与 RPGO，在开始播放数据前录制后端输出：

```bash
ros2 bag record -o "$OUT/firstpart_result" /lio_slam/keyframe /lio_slam/path
```

新关键帧消息为 `rpgo/msg/KeyFrame`。旧 bag 的 `super_lio_slam/msg/KeyFrame` 需要加载旧接口才能导出，工具按 bag 元数据选择类型，避免错误解码。

每段结束后等待后端处理完，停止录制再退出。导出与转换：

```bash
for part in firstpart secondpart; do
  python3 tools/export_superlio.py --bag "$OUT/${part}_result" --out "$OUT/${part}_export"
  python3 tools/lio2glim.py \
    --poses "$OUT/${part}_export/poses.txt" --clouds "$OUT/${part}_export/clouds" \
    --out "$OUT/${part}_dump" --frames-per-submap 10 --voxel-size 0.2 --config src/glim/config
done
ros2 run glim offline_viewer "$OUT/firstpart_dump"
```

在 Viewer 中加载另一会话、配准、创建跨会话约束并优化，保存合并 dump 后导出：

```bash
python3 tools/glim2lio.py --dump "$OUT/merged_dump" --out "$OUT/merged_export" \
  --global-cloud --global-voxel-size 0.2
```

合并后的 `merged.pcd` 可以作为 SuperLIO 重定位的参考地图。单独的 PCD 不包含 GLIM 会话合并所需的完整关键帧和图信息。
