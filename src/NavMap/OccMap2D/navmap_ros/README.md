# navmap_ros

统一的 NavMap 运行包：LIO/RPGO 输入适配、OctoMap 建图、UGV/UAV 二维地图转换、路径升维和 RViz。

| 可执行程序 | 功能 |
| --- | --- |
| `navmap_octomap_node` | 将逐帧扫描及 LIO/RPGO 位姿融合为 OctoMap |
| `map_conversion_oct_node` | 将 OctoMap 转为 UGV/UAV 栅格、高度图和坡度图 |
| `path_converter_node` | 利用高度图将二维路径升维 |

所有运行配置位于 `config/`，入口位于 `launch/`，RViz 预设位于 `rviz/`。
原 `mapconversion` 包已并入此包；`mapconversion_msgs` 仍独立提供原消息接口。

```bash
colcon build --packages-select mapconversion_msgs navmap_ros
source install/setup.bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo map_view:=ugv
```

独立转换分别使用 `ros2 launch navmap_ros map_conversion.launch.py` 和
`ros2 launch navmap_ros path_conversion.launch.py`。

直投点云接入 slam_toolbox 见 [terrain_slam_ros](../../terrain_slam_ros/README.md)。

## OccMap2D 关键参数

下表的“当前值”来自本包 `config/` 中的 **Airy YAML 配置**，不一定等于直接 `ros2 run` 裸启动时的 C++ 默认值。先调整分辨率、净空、UGV 坡度阈值和输入点云密度，再考虑概率模型与缓存参数。

| 参数 | 当前值 / 单位 | 作用与调整影响 |
| --- | --- | --- |
| `resolution` | `0.2` m | OctoMap 的基础体素边长；二维地图继承它。减小可表达更小结构，但增加体素、射线计算和内存消耗 |
| `minimum_z` | `0.6` m | UGV/UAV 共用的最小竖直净空；高度不大于此值的自由区间被排除。按机器人高度或直径及余量设置；不是最低 Z 裁剪，也不负责水平障碍膨胀 |
| `max_slope_ugv` | `0.3`，当前实现为 m/格 | 仅 UGV 使用；估计坡度超过它时设为障碍。**当前代码按栅格索引拟合，不能直接当成角度或无量纲坡度比**，换算见下文 |
| `slope_estimation_size` | `2` 格 | 坡度拟合邻域半径，实际最小值为 2；对应 5×5 格。增大可减弱高度噪声影响，也可能抹平局部坡度变化 |
| `minimum_occupancy` | `10`，边界评分阈值 | 只作用于自由空间边界墙体的重叠评分；提高后弱边界更容易成为未知 `-1`，不是自动变成自由空间。不是三维体素的占用概率阈值 |
| `max_range` | `20.0` m | 射线更新最大距离；更远回波只清理至截断距离，不在截断处添加障碍。减小可缩短射线、减轻计算，但减少远处观测 |
| `min_range` | `1.0` m | 丢弃距离传感器原点过近的回波，用于排除自身或近场干扰 |
| `partial_map_updates` | `false` | 每次收到完整 OctoMap 时重新生成二维地图。RPGO 模式保持 false，使历史位姿修正后旧栅格能够清除 |
| `publish_rate_hz` | `1.0` Hz | 用墙上时间定时器节流地图发布、序列化及 RPGO 重建；不是传感器输入频率，也不保证计算负载下能达到该频率 |

### 分辨率怎么设置

修改 [config/robosense_airy.yaml](config/robosense_airy.yaml) 的 `navmap_octomap` 节点块。例如设为 **10 cm**：

```yaml
navmap_octomap:
  ros__parameters:
    resolution: 0.1
```

`0.05`、`0.1`、`0.2` 分别表示 5、10、20 cm，必须大于 0。当前配置为 `0.2`；上例仅说明改法，不代表配置文件已改成 `0.1`。`map_conversion_oct_node` 从输入 OctoMap 的 `msg.resolution` 读取分辨率，因此不用再设置第二个二维栅格分辨率；UGV 和 UAV 输出使用相同的栅格几何。

修改配置后，重启处理链，再从头播放 bag：

```bash
source install/setup.bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo \
  config:="$PWD/src/NavMap/OccMap2D/navmap_ros/config/robosense_airy.yaml"
```

当前 launch 没有独立声明 `resolution` 参数，应通过上述 YAML 或自定义 `config:=...` 设置。若只接收外部 OctoMap，其分辨率应在上游建图器中修改。

还要检查两个关联因素：

- **前端点云密度**：同文件的 `super_lio_node.ros__parameters.lio.sensor.voxel_fliter_size` 当前为 `0.2` m。若希望 10 cm 地图保留更细结构，可评估将其一起设为 `0.1`；已经被前端滤掉的细节不能靠缩小地图体素恢复。该覆盖块仅由 Airy 一键入口传给 SuperLIO；只运行 `navmap.launch.py` 时，应另外修改并重启已有 LIO。
- **坡度阈值及邻域**：当前坡度实现随分辨率变化。修改 `resolution` 后应按下一节重新计算 `max_slope_ugv`；5×5 格在 0.2 m 分辨率下宽约 1 m，在 0.1 m 下宽约 0.5 m，坡度估计的实际空间尺度也随之改变。

### 当前坡度阈值的单位与换算

[include/Map2D.hh](include/Map2D.hh) 用 `dx`、`dy` 的**栅格索引偏移**拟合地面平面，Z 值使用米；保存的坡度为拟合梯度模长，未除以分辨率。因此当前实现中，设物理坡角为 `theta`，应使用：

```text
max_slope_ugv = resolution * tan(theta)
对应物理坡角 = atan(max_slope_ugv / resolution)
```

计算时三角函数的角度先转换为弧度。示例：

| 希望使用的最大物理坡角 | `resolution: 0.2` 时的阈值 | `resolution: 0.1` 时的阈值 |
| --- | --- | --- |
| 10° | 约 `0.0353` | 约 `0.0176` |
| 15° | 约 `0.0536` | 约 `0.0268` |
| 20° | 约 `0.0728` | 约 `0.0364` |
| 30° | 约 `0.1155` | 约 `0.0577` |

当前 `0.3` 配合 `resolution: 0.2`，对应约 **56.3°**，不是 16.7°；若希望约 16.7°，在该分辨率下应使用约 `0.06`。这些是对当前计算方式的换算，不是对真实台阶可通过性的保证；该判定还依赖点云覆盖、地面高度和拟合邻域。UAV 地图不应用此坡度限制。

本说明保留当前算法行为。若以后把拟合 X/Y 改为米，则应同步重新解释阈值、迁移配置并验证结果，不能继续套用上面的 m/格数值。

### 配置位置与生效顺序

| 文件 / 节点块 | 内容 |
| --- | --- |
| [robosense_airy.yaml](config/robosense_airy.yaml) / `navmap_octomap` | 输入、外参、体素分辨率、射线、概率模型、同步与缓存 |
| 同文件 / `super_lio_node` | Airy 一键入口叠加的前端扫描输出和降采样配置 |
| [map_conversion.yaml](config/map_conversion.yaml) / `map_conversion` | UGV/UAV 共用净空、UGV 坡度限制、边界评分、全量更新和 QoS |
| [path_conversion.yaml](config/path_conversion.yaml) / `path_converter` | 路径高度偏移、碰撞球近似、路径点窗口和 QoS |
| [rpgo_robosense_airy.yaml](config/rpgo_robosense_airy.yaml) / `loop_backend_node` | RPGO 输入适配、关键帧和 SOLiD 描述子 |

YAML 外层节点名必须与上表一致，参数写在该节点的 `ros__parameters` 下。算法参数在构造节点时读入，修改 YAML 后应重启相关节点；不能把 `ros2 param set` 返回成功当作这些内部算法字段已经动态更新。

使用集成 launch 时，`mode` 会覆盖 `pose_source` 和地图节点的 `map_frame`：`lio` 对应 `odometry` / `world`，`rpgo` 对应 `optimized_path` / `map`。`use_sim_time`、`octomap_topic` 等显式 launch 覆盖项也优先于 YAML。自定义坐标系名称时，可直接启动节点并保持上下游配置一致。

## 输入、坐标系与射线参数

这些参数位于 `robosense_airy.yaml` 的 `navmap_octomap` 块。

| 参数 | 当前值 | 关键约定 |
| --- | --- | --- |
| `cloud_topic` / `odom_topic` | `/lio/cloud_world` / `/lio/odom` | 每帧去畸变扫描与连续里程计；不能用累计点云代替扫描 |
| `cloud_coordinates` | `odom` | 可取 `odom`、`body`、`sensor`，决定如何将点还原到机体系；不是只修改消息标签 |
| `odom_frame` / `body_frame` / `sensor_frame` | `world` / `imu` / `rslidar` | 点云 frame_id 应匹配所选坐标系；里程计 parent/child 应为 `odom_frame` / `body_frame` |
| `body_from_sensor` | `[0,0,0,180,0,-90]` | `T_body_sensor`，顺序 `[x,y,z,roll,pitch,yaw]`，平移米、角度度，旋转为 `Rz*Ry*Rx`。同时影响射线原点及 sensor 系扫描变换，必须对应实际标定 |
| `pose_source` / `map_frame` | YAML 为 `odometry` / `world` | 通常交给集成 launch 的 `mode` 覆盖；裸节点在 odometry 模式要求 map_frame 等于 odom_frame |
| `optimized_path_topic` | `/lio_slam/path` | optimized_path 模式使用；每个优化位姿需要对应原扫描的精确时间戳，位姿顺序严格递增 |
| `octomap_topic` | `/navmap/octomap_binary` | 输出体素地图；集成 launch 通过同名参数统一设置发布者和转换节点订阅 |
| `point_stride` | `1` | 每隔多少个输入点保留一个，必须至少为 1；增大可降计算量，也会减少射线与自由空间覆盖 |
| `sync_tolerance_s` | `0.05` s | 插值时扫描与前后两侧里程计样本的间隔分别不能超过它；不能用增大该值修复错误时间域 |
| `sync_queue_size` | `200` 条 | 同步队列容量，也限制等待优化路径选帧的非关键帧缓存；最少 2，增大会增加内存占用 |
| `max_keyframes` | `10000` 帧 | 可接受的优化路径长度上限，不是 OctoMap 的体素数量上限；超限会拒绝该路径，不会自动截断 |
| `subscriber_qos_reliable` | `true` | 点云和里程计共用；若上游只提供 Best Effort，需设为 false 才能匹配 |

Airy 的 `body_from_sensor` 与原始 SuperLIO 标定相符；SuperLIO 的 `lio.extrinsic.lidar_imu` 是平移加 3×3 旋转矩阵的 12 项形式，不能直接复制为这里的 6 项外参。雷达射线起点为每帧位姿变换后的传感器原点，不是 world 原点。

### OctoMap 概率模型

| 参数 | 当前值 | 含义与范围 |
| --- | --- | --- |
| `sensor_model.hit` | `0.7` | 命中占用更新概率，必须在 `(0.5,1)`；增大后端点更快倾向占用，也更难被随后自由观测清除 |
| `sensor_model.miss` | `0.4` | 穿过体素的自由更新概率，必须在 `(0,0.5)`；越低，单次自由观测的清除作用越强 |
| `sensor_model.min` | `0.12` | 累积概率下限，必须在 `(0,0.5)`；限制反复自由观测后的饱和程度 |
| `sensor_model.max` | `0.97` | 累积概率上限，必须在 `(0.5,1)`；越接近 1，反复命中后的占用状态可能越难清除 |

先保留这组值，排除运动畸变、时间同步和外参错误后，再调整概率模型。它们与 `minimum_occupancy` 的边界评分不是同一个概念。

## 地图转换与 UGV/UAV 的区别

`map_conversion.yaml` 的 `minimum_z`、边界评分和输入体素地图由两张输出共用；只有 UGV 额外使用 `max_slope_ugv`。没有单独的 UAV 栅格分辨率参数。

- 集成入口的 `/map` 是上游 `/mapUGV` 的重映射；`/mapUAV` 是自由空间投影，两者始终同时生成。
- `map_position_z: 0.0` 只设置输出二维栅格平面的 Z 位置，不改变输入点云高度、净空或地面高度估计。
- `slope_estimation_size` 的邻域为 `(2r+1)×(2r+1)` 格；代码将小于 2 的值提升到 2。分辨率变化后应重新检查实际邻域大小。
- `minimum_occupancy` 对边界处占用体素与邻近自由高度区间的重叠评分设门槛；当前评分由整数百分比乘 2 后截断到 100。不要将它解释成传感器模型的 10% 概率门槛。

转换节点当前的 `subscriber_qos_reliable`、`subscriber_qos_transient_local`、`publisher_qos_reliable`、`publisher_qos_transient_local` 均为 true，与本包的 OctoMap 输出和 RViz 预设匹配。这些输出 QoS 字段控制 UGV/UAV、heightMap 和 slopeMap；`/visualization_*` 诊断话题仍使用 Reliable / Volatile。外部 OctoMap 发布者若为 Volatile，应将转换节点的 `subscriber_qos_transient_local` 改为 false。

## 路径升维参数

仅在 `convert_path:=true` 或单独启动 `path_conversion.launch.py` 时使用 `path_conversion.yaml`。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `path_offset` | `0.0` m | 相对窗口中地面高度的目标 Z 偏移；UGV 可按机体参考点高度设置，UAV 可设所需离地高度 |
| `path_smothing_length` | `5` 个路径点 | 保留上游拼写。用于高度窗口，当前算法取窗口中的最大地面高度，再加 path_offset；不是均值滤波，也不是 5 m，建议使用正整数 |
| `use_collision_sphere` | `false` | true 时用球体近似检查地面/顶面并沿 Z 调整路径，适合评估 UAV 净空；不会改变 UGV/UAV 地图的发布 |
| `collision_radius` | `0.3` m | 仅在球体检查开启时使用；按机器人包络及余量设置，并与 minimum_z、path_offset 一起考虑 |
| `subscriber_qos_reliable` / `subscriber_qos_transient_local` | `true` / `false` | 高度图和输入路径共用订阅 QoS；输入规划器路径通常为 Volatile |
| `publisher_qos_reliable` / `publisher_qos_transient_local` | `true` / `true` | 输出 `/plan_3d` 的 QoS |

路径与高度地图需在同一坐标系。该实现只调整路径高度，不重新搜索 XY 路线，也不替代完整三维碰撞检测与可行性判定。当前默认配置为地面路径用途；仅设置 `map_view:=uav` 不会自动开启碰撞球或设置飞行高度。

## RPGO 与前端的关联参数

以下参数由 `rpgo` / `super_lio_slam` 读取，放在 NavMap 配置中是为了统一 Airy 接入，不能混同为地图分辨率。

| 参数 | 当前值 | 调整影响 |
| --- | --- | --- |
| `keyframe_distance_m` / `keyframe_angle_deg` / `keyframe_max_interval_s` | `1.0` m / `10.0`° / `1.0` s | 任一条件达到即可选关键帧；降低阈值使关键帧更密，增加优化、缓存及重建成本 |
| `path_max_poses` | `10000` | RPGO 发布的优化路径窗口；建议与 NavMap max_keyframes 一致，且不能大于后者。窗口缩小时地图会只保留当前窗口内关键帧的观测 |
| `solid_fov_up` / `solid_fov_down` | `90.0`° / `0.0`° | 传感器系视场；来自本地 Airy 安装方向与扫描观测，不是所有 Airy 安装方式的通用值 |
| `solid_min_range` / `solid_max_range` | `1.0` / `60.0` m | SOLiD 描述子范围，不决定 OctoMap 的 20 m 射线范围 |
| `solid_voxel_size` | `0.3` m | SOLiD 内部降采样，与 OctoMap resolution、前端扫描降采样是三个独立参数 |
| `solid_num_range` / `solid_num_angle` / `solid_num_height` | `40` / `60` / `32` | 描述子分箱数量；增大会改变描述子几何和计算量，已有 Session 缓存的几何也需匹配 |
| `solid_candidate_count` / `solid_min_similarity` | `30` / `0.99` | 回环候选数量与最低相似度，后者越大越严格；通过检索仍需配准及图优化验收 |
| `lio.sensor.voxel_fliter_size` | `0.2` m | SuperLIO 前端点云降采样边长，影响输入扫描细节与前端计算，保留上游参数拼写 |
| `lio.output.map` / `lio.output.dense` / `lio.output.pub_step` | `true` / `false` / `1` | 当前每帧发布降采样扫描；dense=true 改为稠密扫描会明显增加点量。保留逐帧输出有利于 RPGO 和 NavMap 精确按时间戳对应扫描 |

RPGO 的 `cloud_topic`、`odom_topic`、`cloud_coordinates`、frame_id 和 `body_from_sensor` 必须与 NavMap 和前端保持一致。仅增大 max_keyframes 不会让已被 RPGO 路径窗口排除的关键帧重新出现。

## 启动参数与修改示例

| 启动参数 | 含义 |
| --- | --- |
| `mode:=lio/rpgo` | 连续里程计建图 / 优化关键帧重建；默认 lio |
| `map_view:=ugv/uav` | 只选择初始 RViz 显示层；不切换机器人碰撞模型、不停止另一张地图 |
| `use_sim_time` | Airy 一键入口默认 true，需 bag 提供 `/clock`；`navmap.launch.py` 默认 false；实机按实际时间源选择 |
| `config` / `map_config` / `path_config` / `rpgo_config` | 分别替换输入/体素、地图转换、路径升维、RPGO Airy YAML |
| `sensor_config` | SuperLIO 原始传感器配置；随后再叠加 config 文件内的 super_lio_node 块 |
| `backend_config` / `registration_config` | RPGO 的回环图优化参数文件 / 配准参数文件，详见 [RPGO 说明](../../RPGO/README.md) |
| `map_topic` / `uav_map_topic` / `octomap_topic` | 集成入口默认 `/map` / `/mapUAV` / `/navmap/octomap_binary`；独立转换入口的 UGV 默认 `/mapUGV` |
| `convert_path` / `path_in` / `path_out` | 默认 false / `/plan` / `/plan_3d`；路径升维开关与输入输出话题 |
| `rviz` / `rviz_config` | Airy 入口默认打开 RViz；无图形界面运行用 rviz:=false，自定义预设用 rviz_config |

例如在 0.1 m 分辨率下，按约 20° 的最大坡角设置地面地图：先修改 `robosense_airy.yaml` 的 resolution 为 0.1，再修改 `map_conversion.yaml`：

```yaml
map_conversion:
  ros__parameters:
    minimum_z: 0.6       # 示例值；按实际机器人净空设置
    max_slope_ugv: 0.0364
    partial_map_updates: false
```

```bash
ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo map_view:=ugv \
  config:="$PWD/src/NavMap/OccMap2D/navmap_ros/config/robosense_airy.yaml" \
  map_config:="$PWD/src/NavMap/OccMap2D/navmap_ros/config/map_conversion.yaml"
```

两个示例都需要编辑原 YAML 的对应键，保留其余参数；也可以复制完整配置后通过文件路径覆盖。上述数值是说明配置关系的例子，不会自动改写仓库当前配置。

## 调参顺序与常见现象

先确认话题、时间戳、坐标系和外参，再设置 resolution 与前端扫描密度，随后按平台设置 minimum_z 和 UGV 坡角，最后调整邻域、边界评分及性能。每轮尽量只改变一组参数，用同一段 bag 对比 UGV/UAV 输出。

| 现象 | 优先检查 |
| --- | --- |
| 两张地图都是灰色或没有输出 | 是否有带自由体素的 OctoMap、输入同步/frame_id/QoS 是否匹配，以及观察到的净空是否满足 minimum_z |
| 设成 0.05 m 但细节没有增加 | 前端可能仍用较大体素、原始扫描覆盖不足；仅细化输出网格不能恢复已滤掉的点 |
| UGV 的坡道没有被拦住 | 按实际 resolution 换算阈值；检查高度覆盖和有效坡度估计，不要将 0.3 直接当作约 16.7° |
| 平坦区域出现坡度障碍 | 检查重力对齐、地面高度噪声，再联合调整物理坡角阈值和邻域；增大邻域也可能弱化局部台阶 |
| CPU 高或回环后更新慢 | 降低发布/重建频率、减小射线范围，或增大体素/点间隔；降低 publish_rate_hz 不会减少 LIO 模式逐帧插入 OctoMap 的工作量 |
| 回环后旧障碍残留 | 使用 mode:=rpgo、保持 partial_map_updates=false，并确认历史关键帧扫描缓存完整 |
| 提示缺少关键帧扫描 | 所有处理节点应在 bag 播放前启动；检查同一时间域与同步缓存，不要直接改时间戳来凑齐 |
| 改 YAML 后看不到变化 | 确认传入的文件、节点块和 launch 覆盖项，重启相关节点；检查源文件与安装目录是否为 symlink-install |


完整运行说明见 [NavMap README](../../README.md)。

转换算法源自 LTU-RAI 的 OccMap2D，Copyright (c) 2024 Scott Fredriksson；
原 MIT 许可证保留在 [LICENSE](LICENSE)。上游来源、论文和引用信息保留在
[OccMap2D README](../README.md)。
