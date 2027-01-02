# terrain_slam_ros

## Airy 直接投影与 slam_toolbox

`terrain_slam.launch.py` 运行 WEG-LIO、`terrain_scan_node` 和异步 slam_toolbox。
投影节点直接处理同一时间戳的 `/lio/cloud_world`、`/lio/odom`，使用逐帧去畸变扫描。可在工作区根目录单独构建这条链路。

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source install/setup.bash
export PATH=/snap/cmake/current/bin:$PATH
colcon build --build-base build/terrain --install-base install/terrain \
  --packages-select terrain_slam_ros
source install/terrain/local_setup.bash
ros2 launch terrain_slam_ros terrain_slam.launch.py
```

另一个终端在节点就绪后播放数据。Airy bag 使用设备时间戳，回放用 `--clock` 驱动 ROS 定时器。扫描、二维点云、平面 TF 和局部地图保留原始扫描时间戳。

```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/ros/dataset/Robosense/robosenseAiry-slamtoolbox --clock --rate 1.0
```

已有 WEG-LIO 时添加 `start_lio:=false`。单独查看扫描和地形时添加 `start_slam:=false`，实机使用 `use_sim_time:=false`。启动时用 `config:=/绝对路径/terrain_airy.yaml` 和 `slam_config:=/绝对路径/slam_toolbox_airy.yaml` 指定参数。使用新 ROS domain 回放，或重启节点后再从头播放。每组 TF 和 /map 各由一个发布者负责。

| RViz 显示 | 含义 |
| --- | --- |
| LaserScan /navmap/scan | 每束最近实体命中，未命中为 +Inf |
| PointCloud2 /navmap/cloud_2d | 在 scan_2d 水平面上重建有限距离回波，Z=0 |
| Map /navmap/traversability | 逐帧局部通行图，Volatile，0 为观测到的可通行地面，100 为危险或障碍，-1 为未知 |
| Map /map | slam_toolbox 二维占用图，Transient Local。射线经过的自由空间与底盘所需地面支持是两种信息 |

启动入口默认打开 [terrain.rviz](rviz/terrain.rviz)，自动选择全局 `map` 或仅投影时的 `odom_2d`。无图形界面时加 `rviz:=false`，自定义预设可传 `rviz_config:=/绝对路径/自定义.rviz`。默认叠加全局地图、局部代价和青色激光回波，红绿坐标轴表示底盘。单独检查二维点云时关闭 Virtual scan，打开 Projected XY cloud，橙色点与扫描端点重合。查看局部未知区域时关闭 SLAM map 并把 Local terrain 的 Color Scheme 切换为 map。

已有处理链时，在同一环境中单独打开查看器：

```bash
rviz2 -d "$(ros2 pkg prefix --share terrain_slam_ros)/rviz/terrain.rviz" -f map --ros-args -p use_sim_time:=true
```

TF 关系为 `map → odom_2d → base_footprint → scan_2d`。适配器用 WEG-LIO 水平位置与 yaw 发布中间一段，虚拟扫描原点在 IMU 正上方相同 XY，距底盘平面高度取 sensor_height。当前模型假设 IMU 与雷达共原点，车体前向由 yaw_offset_deg 标定。实际底盘存在安装偏移时需要先做外参换算。

### 地形参数与观测限制

[terrain_airy.yaml](config/terrain_airy.yaml) 开启逐帧稠密输出。输入点云和里程计必须同时间、同 world 系。可靠订阅匹配 WEG-LIO，Best Effort 前端用 `reliable_inputs: false`。同步队列超限会丢弃未配对消息。

每帧在重力对齐的局部坐标系中沿各扇区由近向远跟踪最低回波。用上一段坡度预测下一格地面高度，检查高度突变和相邻扇区横坡。连续的超限纵坡只进入局部代价图。每个角度只保留最近实体命中，缺测、遮挡和地面跟踪中断处保留未知。局部图反映单帧采样证据，尚未覆盖车体足迹膨胀、完整净空验证或历史融合。

| 参数 | Airy 示例与用途 |
| --- | --- |
| sensor_height、yaw_offset_deg | 示例 0.8 m、0°，按实测 IMU 离地高度及前向安装角设置 |
| resolution、ground_sectors、scan_bins | 0.2 m、180 个地面扇区、720 束虚拟扫描。最终 /map 独立使用 [slam_toolbox_airy.yaml](config/slam_toolbox_airy.yaml) 的 0.05 m |
| seed_radius、seed_tolerance、seed_fit_error | 2.5 m 内寻找初始地面，允许偏差 0.22 m。倾斜种子需下一格支持，预测残差 0.04 m 内 |
| max_ground_gap、max_step | 最大地面观测间隔 0.6 m，最大高度预测残差 0.12 m。超过间隔后停止沿该方向延伸地面 |
| max_slope_deg、ground_model_deg | 通行坡角 22°，起始斜面模型上限 40°。阈值需按底盘校准 |
| obstacle_min、clearance | 当地地面上方 0.14–1.6 m 的回波作为障碍候选 |
| allow_height_slice、slice_min_z、slice_max_z | 无地面轨迹的方向允许用雷达相对高度 -0.12 至 0.7 m 的切片生成扫描。可关闭此回退以检验纯地面模型。切片可能将未识别的远坡误作障碍 |
| min_range、max_range、scan_time | 1–15 m、0.1 s。量程与 slam_toolbox 配置保持一致，已去畸变扫描的 time_increment 为零 |
| grid_rate_hz | 局部通行图按传感器时间限频至 3 Hz |

本地 Airy 数据的主要回波位于雷达水平面上方。该数据可验证扫描、TF 和 slam_toolbox 建图，缺少持续的地面证据来验证真实坡道通行。用 `python3 src/NavMap/terrain_slam_ros/test/test_terrain.py` 复现合成坡道与障碍测试。

### 本地 Airy 回放检查

完整 78.24 s bag 以 1 倍速回放。在独立 ROS domain 中记录 739 帧前端世界点云、623 帧扫描和对应二维点云，所有已发布扫描均可按时间戳匹配输入点云、里程计和动态 TF。扫描每帧有效束数中位数 201/720。监测到 80 次 /map 发布，最终 236×249 格，分辨率 0.05 m。局部通行图共 158 帧，每帧自由格均为 0。运行期间同步队列有未配对告警，输入点云到扫描输出存在损失。测试结果见工作区 `test_results/navmap/terrain_reliable/stats.json` 和 `airy.png`。合成测试覆盖连续坡道、斜坡起步、坡上障碍、陡坡、台阶、地面断档和地面缺失。该组记录来自 SuperLIO 时期的历史验证。
