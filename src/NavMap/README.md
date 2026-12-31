# NavMap：LIO / RPGO → OctoMap → 二维导航地图

`mapconversion` 的运行节点已合并进 `navmap_ros`。现在只有一个运行包负责输入适配、地图转换、路径转换与可视化；`mapconversion_msgs` 独立保留，维持原来的高度图/坡度图消息类型。

```text
NavMap/
├── navmap_ros/
│   ├── src/       # navmap_octomap_node、map_conversion_oct_node、path_converter_node
│   ├── include/   # OccMap2D 转换算法
│   ├── config/    # 所有运行参数 YAML
│   ├── launch/    # 一键启动、独立转换、可视化入口
│   ├── rviz/      # LIO/RPGO × UGV/UAV 预设
│   ├── test/
│   └── LICENSE    # 保留 OccMap2D 上游 MIT 许可
└── OccMap2D/mapconversion_msgs/  # 独立消息包
```

转换算法来自 OccMap2D，上游来源和引用信息见 [原项目说明](OccMap2D/README.md)。

```text
/rslidar_points + /rslidar_imu_data
                  │
               SuperLIO
                  │ /lio/cloud_world（每帧去畸变扫描，world 系）
                  │ /lio/odom（world → imu）
                  ├────────────────────────────────┐
                  │                                │
        mode:=lio：连续位姿                  RPGO：SOLiD + PGO
                  │                                │ /lio_slam/path
                  └────────── navmap_octomap ───────┘
                                   │ /navmap/octomap_binary
                               OccMap2D
                                   │
                        /map、/mapUAV、/heightMap、/slopeMap
```

## 为什么需要适配节点

OccMap2D 使用已观测的**自由体素**寻找可通行区域，需要通过逐帧扫描与雷达原点进行射线更新。
`/lio/cloud_world` 虽然在 world 系，雷达原点仍是当帧传感器的位置，不能将 world 原点当作每条射线的起点。也不能直接把 RPGO 的 `/lio_slam/map` 或合并后的 PCD 当成一次扫描输入：合并点云丢失了各帧射线原点。

`navmap_octomap_node` 将去畸变扫描与同时间的里程计同步，将点恢复到机体系，再用对应位姿转换扫描和雷达原点。时间不完全相同时，采用位置线性插值和旋转 SLERP；不对超出 `sync_tolerance_s` 的区间插值。

- **LIO 模式**：按连续里程计增量插入 OctoMap，输出 frame 为 `world`，不处理回环。
- **RPGO 模式**：按 `/lio_slam/path` 中的关键帧时间戳选取缓存扫描，并采用各帧最新优化位姿。仅增加关键帧时增量插入；历史位姿变化或路径窗口缩小时清空体素并重建。OccMap2D 同时清空旧二维栅格，避免旧墙体残留。输出 frame 为 `map`。

适配器只依赖标准 ROS 消息和 OctoMap，不依赖 RPGO 自定义消息或其核心库；其他后端也可提供同样格式的优化关键帧路径。

## 编译

已构建 SuperLIO / RPGO 的工作区中，编译消息包与统一运行包：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source install/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --executor sequential --packages-select mapconversion_msgs navmap_ros
source install/setup.bash
```

运行包依赖保留的 `mapconversion_msgs`；其他依赖包括 `octomap`、`octomap_msgs`、`octomap_ros`、Eigen 和 ROS 标准消息。本机已安装 OctoMap 依赖。本适配器自己调用 OctoMap 库，不需要另外启动 `octomap_server`。

本机 `/usr/bin/cmake` 指向 Snap 包装器。如果在受限进程中出现 `snap-confine` 错误，可在当前终端使用实际二进制目录，再执行上面的构建；CMake 4 还需补充兼容参数：

```bash
export PATH=/snap/cmake/current/bin:$PATH
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --executor sequential --packages-select mapconversion_msgs navmap_ros \
  --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

## 包合并后的命令

原 `ros2 launch mapconversion map_conversion.launch.py` 改为 `ros2 launch navmap_ros map_conversion.launch.py`。
原 `ros2 launch mapconversion path_conversion.launch.py` 改为 `ros2 launch navmap_ros path_conversion.launch.py`。
原有 `ros2 launch navmap_ros ...` 命令保持可用。三个可执行程序现在都由 `ros2 run navmap_ros <节点名>` 启动，话题和 `mapconversion_msgs/msg/HeightMap`、`SlopeMap` 类型保持原样。

本机旧 `mapconversion` 源包及构建/安装目录已备份到工作区 `test_results/navmap/package_merge_backup/`，不会再被 `src` 下的包发现过程识别。上游 Git 历史仍保留在 `OccMap2D/.git`。

## Airy 数据集：一键启动

先启动所有处理节点，等待进程正常启动后，再播放 bag。两个终端都需要 source 工作区。

终端 1，LIO 直接生成地图：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=lio
```

或者启动 LIO + RPGO + 地图生成：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo
```

可选录制 RPGO Session：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo \
  session_dir:="$PWD/maps/airy_session"
```

终端 2，播放本地约 78 秒的 Airy bag：

```bash
ros2 bag play /home/ros/dataset/Robosense/robosenseAiry-slamtoolbox --clock --rate 0.5
```

bag 中包含 `/rslidar_points` 和 `/rslidar_imu_data`。Airy 入口默认 `use_sim_time:=true`；实机运行改为 `use_sim_time:=false`。
该 bag 的消息 header 时间与录包时间不在同一时间域，已有 Airy LIO 配置保留传感器时间；适配器按消息时间同步，二维地图也保留输入时间戳。不要把其中一路单独改成 wall time。

Airy 入口现在默认打开 NavMap 专用 RViz：LIO 模式自动使用 `world`，RPGO 模式自动使用 `map`，地图订阅已配置 Reliable / Transient Local。无图形界面运行时添加 `rviz:=false`。

## 可视化

已有处理节点时，只打开查看器，不重复启动 LIO / RPGO：

```bash
ros2 launch navmap_ros visualization.launch.py mode:=rpgo
# LIO 模式：mode:=lio；实机运行：use_sim_time:=false
```

也可一次启动整个处理链和查看器：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo rviz:=true
```

OccMap2D **同时生成两张二维地图**，它们来自同一张 OctoMap：

| 地图 | 集成入口的话题 | 含义 |
| --- | --- | --- |
| UGV 地图 | `/map`（由上游 `/mapUGV` 重映射） | 自由空间与边界，并将超过 `max_slope_ugv` 的地面区域设为障碍 |
| UAV 地图 | `/mapUAV` | 可容纳净空的自由空间投影及边界，不叠加地面坡度限制 |

两张地图均为 `nav_msgs/OccupancyGrid`，并不因为查看其中一张而停止发布另一张。平坦区域的结果可能相同；坡道、台阶附近通常更容易看到差异。UAV 输出仍是二维投影，三维飞行路径还需结合 `/heightMap` 的地面/顶面约束及机器人尺寸；不能将它视为完整三维碰撞地图。

默认二维俯视显示 UGV 地图、机器人坐标轴和轨迹；RPGO 模式额外显示已接受回环的红色连线。选择 UAV 显示：

```bash
# 整套启动，显示 UAV 地图
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo map_view:=uav
# 已有处理节点，只打开 UAV 查看器
ros2 launch navmap_ros visualization.launch.py mode:=rpgo map_view:=uav
```

`map_view:=ugv` 切回地面机器人地图。`map_view` 只选择初始显示层，不改变建图参数、净空或路径碰撞模型。左侧两张地图都在独立显示项中；切换时关闭当前项、勾选另一项，避免它们叠在一起。
左侧 Displays 可按需勾选：

| 显示项 | 话题 / 用途 |
| --- | --- |
| UGV ground map | `/map`，含地面坡度限制，默认显示 |
| UAV free-space map | `/mapUAV`，自由空间投影；`map_view:=uav` 时默认显示 |
| Live deskewed scan | `/lio/cloud_world`，当前去畸变点云 |
| Optimized 3D map / Local 3D map | RPGO 的 `/lio_slam/map` / LIO 的 `/lio/local_map` |
| Optimized trajectory / LIO trajectory | `/lio_slam/path` / `/lio/path`，绿色轨迹 |
| Accepted loop closures | `/lio_slam/loop_markers`，RPGO 回环 |
| Terrain diagnostics | 地面高度、天花板高度和坡度；查看诊断时先关闭 UGV/UAV 地图，再选择一层，避免覆盖 |
| Planner paths | `/plan` 和 `/plan_3d`，按需开启 |

三维点云默认关闭以便查看二维地图；打开对应点云项后，可在右侧 Views 选择保存的 `3D map overview`，或将视角类型改为 `Orbit`。UGV 配置为 `navmap_ros/rviz/lio.rviz`、`rpgo.rviz`；UAV 对应 `lio_uav.rviz`、`rpgo_uav.rviz`。`rviz_config:=/绝对路径/自定义.rviz` 可以替换预设；`map_topic`（UGV）、`uav_map_topic`、`path_in`、`path_out` 会同时传给查看器。

仅启动地图模块时，也支持 `ros2 launch navmap_ros navmap.launch.py mode:=rpgo use_sim_time:=true rviz:=true`。该入口默认不启动 RViz，Airy 一键入口默认启动。RPGO 自带的 RViz 被关闭，因此不会重复打开两个窗口。

本入口沿用 Airy 原配置的标定，另外覆盖 `lio.sensor.voxel_fliter_size=0.2`，输出每帧降采样扫描供地图生成和 RPGO 共用。不会改写原始 Airy YAML。

## YAML 配置

| 文件 | 内容 |
| --- | --- |
| `navmap_ros/config/robosense_airy.yaml` | 输入话题、坐标系、雷达外参、OctoMap 参数、LIO 地图输出覆盖参数 |
| `navmap_ros/config/rpgo_robosense_airy.yaml` | RPGO Airy 输入适配、SOLiD 视场、关键帧与优化路径长度 |
| `navmap_ros/config/map_conversion.yaml` | 净空、坡度、占用阈值、更新方式和地图 QoS |
| `navmap_ros/config/path_conversion.yaml` | 路径高度偏移、碰撞球、平滑和路径 QoS |

使用自己的配置文件：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo \
  config:="$PWD/src/NavMap/navmap_ros/config/robosense_airy.yaml" \
  map_config:="$PWD/src/NavMap/navmap_ros/config/map_conversion.yaml" \
  rpgo_config:="$PWD/src/NavMap/navmap_ros/config/rpgo_robosense_airy.yaml"
```

关键参数、当前值、单位、修改位置和调参排查统一维护在 [navmap_ros 参数说明](navmap_ros/README.md#关键参数)。

最先检查 `resolution`、`minimum_z`、`max_slope_ugv` 和前端扫描降采样。其中分辨率在 `navmap_ros/config/robosense_airy.yaml` 的 `navmap_octomap.ros__parameters.resolution` 设置，单位为米，二维 UGV/UAV 地图自动继承。

**当前坡度实现按栅格索引拟合**：阈值应按 `max_slope_ugv = resolution × tan(最大物理坡角)` 换算。当前 0.3 配合 0.2 m 分辨率约对应 56.3°，不能直接解释成 16.7°。换算表、10 cm 配置例子及实现边界见 [分辨率与坡度说明](navmap_ros/README.md#分辨率怎么设置)。

Airy 的 SOLiD 视场使用当前本地 bag 的传感器系：首帧测得仰角约 +0.26° 至 +88.13°，因此设为 0° 至 90°；更换安装方向或驱动坐标约定时需重新检查。

## 接入已经启动的 LIO / RPGO

只启动地图模块，不重复启动前端和后端：

```bash
ros2 launch navmap_ros navmap.launch.py mode:=lio use_sim_time:=true
# 或：
ros2 launch navmap_ros navmap.launch.py mode:=rpgo use_sim_time:=true
```

修改 YAML 的 `cloud_topic`、`odom_topic`、`cloud_coordinates`、`odom_frame`、`body_frame`、`sensor_frame` 和 `body_from_sensor` 即可适配其他 LIO。输入必须是**逐帧去畸变扫描**和连续里程计；不要使用累计地图。
`cloud_coordinates` 可取 `odom`、`body`、`sensor`；话题消息的 frame_id 必须匹配相应配置。

RPGO 模式要求路径中每个 PoseStamped 的时间戳为对应原始扫描时间，frame_id 为 `map`。适配节点必须在 bag 播放前启动，才能缓存所需关键帧。缺少历史扫描时会报警并等待，不会发布缺帧地图。默认保留最多 10000 个优化关键帧；`max_keyframes` 与 RPGO 的 `path_max_poses` 应保持一致。非关键帧只保留有界等待队列；历史关键帧缓存随路径增长，长序列应根据内存调整路径窗口。

本启动入口按 `mode` 将输出 frame 设为 `world` / `map`。采用其他坐标系名称时可以直接用 YAML 启动 `navmap_octomap_node` 与地图转换节点，并同步修改两者的 `map_frame`。

回环重建在适配节点内串行执行；长序列或频繁回环时更新会变慢。可以减小范围、降低重建频率、调大体素或放慢 bag。该模块生成导航地图；完整 Nav2 运行仍需要机器人底盘 TF、定位、规划器和控制器等配置。LIO 模式的导航全局坐标系应使用 `world`。

## 路径升维和保存地图

二维规划器已发布 `/plan` 时，可在上述入口增加：

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo convert_path:=true
```

输出 `/plan_3d`。规划路径和高度地图必须在同一坐标系；路径升维不替代完整碰撞检测或运动学约束。

如果已安装 `nav2_map_server`，可分别保存两张地图：

```bash
mkdir -p maps/airy_nav
ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/maps/airy_nav/ugv_map"
ros2 run nav2_map_server map_saver_cli -t /mapUAV -f "$PWD/maps/airy_nav/uav_map"
```

独立转换外部 OctoMap 时使用 `ros2 launch navmap_ros map_conversion.launch.py`。默认输入 `/octomap_binary`、输出 `/mapUGV`，可用 `config`、`octomap_topic`、`map_topic`（UGV）、`uav_map_topic` 参数覆盖；外部发布者若使用 Volatile，请在 YAML 中将 `subscriber_qos_transient_local` 设为 false。

## 验证

```bash
ROS_DOMAIN_ID=91 python3 src/NavMap/navmap_ros/test/test_pipeline.py
```

集成测试启动真实 ROS 节点，检查里程计插值、射线不从 world 原点发出、时间戳保留、RPGO 历史位姿平移后的体素和二维地图重建，以及缺少关键帧时等待后补齐。坡面用例检查 UGV 将过陡区域标为障碍，而 UAV 仍保留对应自由区域；路径升维用例验证合并后的节点仍能接收原 `mapconversion_msgs/HeightMap` 并正确应用高度偏移。共四项用例，请使用空闲 ROS domain。

本机已完整回放上述 Airy bag（0.5 倍速）：输出 765 帧 LIO 扫描、127 个优化关键帧和 155 次二维地图更新；接受 2 次回环并触发 2 次体素重建。最终 `/map` 为 83×85 栅格、0.2 m 分辨率，其中自由栅格 2888、障碍栅格 249。统计和日志保存在工作区 `test_results/navmap/airy_rpgo.json`、`airy_rpgo_pipeline.log`（生成结果不进入版本控制）。这些是本次数据和配置的运行检查，不代表导航性能评估。

双图检查已同步接收 `/map` 与 `/mapUAV`，核对两者时间戳、坐标系和栅格几何一致。本次 1 倍速 Airy 回放的最终地图有 58 个栅格值不同，其中 31 个栅格在 UGV 中为障碍、在 UAV 中为自由。两张地图分别导出至 `test_results/navmap/airy_ugv_map.yaml` 与 `airy_uav_map.yaml`，并排预览为 `airy_ugv_uav_comparison.png`。
