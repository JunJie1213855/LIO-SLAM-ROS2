# m_detector：离线动态点双向清理

支持直接读取 RPGO 标准 Session，无需转换、重命名扫描或生成 `pose.txt`。动态点清理仍是独立于 LAMM 地图合并的步骤。

## 统一地图更新入口

也可使用 `session_align update.launch.py`，设置 `method: m_detector`、`session` 和 `output_dir`。支持单个或已对齐的合并 Session；合并输入由适配器递归拆分为各原始时间序列，使用公共位姿分别清理，再合成标准更新 Session、删除图层和 BA 静态观测。无需手动准备文件。见 [统一更新说明](../../SessionAlign/README.md#选择地图更新方法) 和 [任务模板](../../SessionAlign/config/update_m_detector.yaml)。

## RPGO Session 直接输入

```text
session-A/
├── Scans/000000.pcd, 000001.pcd, ...
├── optimized_poses.txt   # KITTI 12 列，parent_from_sensor
├── times.txt             # 秒，每帧一个时间戳
└── session.yaml          # version: 1，scan_frame: sensor
```

扫描编号必须从零连续，位姿、扫描、时间戳数量一致，Session 必须完成录制。编号可带前导零。使用真实扫描路径读取，不要求改成 `pcd/1.pcd`。时间戳必须不递减；具有跨来源时钟回跳的合并 Session 不应作为单条时间序列直接输入，需分别处理原始 Session。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select m_detector --executor sequential
source install/setup.bash
ros2 launch m_detector load_cloud_rgb.launch.py \
  session_dir:="$PWD/maps/LiLOC/sessions/session-A" \
  output_dir:="$PWD/maps/LiLOC/m_detector/session-A" \
  is_rgb:=false rviz:=true
```

`output_dir` 必须是输入 Session 外尚不存在的目录。B、C 分别换成对应的 `session_dir` 与新输出目录运行。这里只做逐会话动态清理，不自动完成 A/B/C 配准融合。

新入口将局部扫描直接送入检测器，使用 `optimized_poses.txt` 的传感器位姿，忽略算法文件中的额外 LiDAR 外参，避免重复坐标变换。时间戳从秒转换为相对首帧的秒数，不受 `is_rgb` 影响；`is_rgb` 在新入口中仅选择 RGB 或 XYZ/XYZI 扫描读取方式。检测阈值和视场仍需通过 `params_file` 按传感器调整。

输出在 `output_dir/once_saved/` 与 `output_dir/twice_saved/`，内部双向处理沿用一基编号，不修改原始 Session。最终累计静态图为 `twice_saved/twice_scan.pcd`；这些输出仍是原生检测结果，不是标准 Session 导出。

RViz 的 Fixed Frame 使用 `camera_init`；添加 `/cloud_effected`（动态点）与 `/cloud_dyn_obj_removed`（静态点）两个 PointCloud2，选择 FlatColor 并分别设红色、绿色。节点处理完成后退出，实时话题不提供离线回放。

## 旧格式输入

继续支持 `load_dir` 下的 `pose.txt` 与 `pcd/1.pcd`。旧格式 `is_rgb=false` 时位姿时间戳使用纳秒，`is_rgb=true` 时使用秒。`load_dir` 与 `session_dir` 二选一。

<a id="parameters"></a>
## 执行方法与参数

在工作区根目录构建并加载环境后运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select m_detector --executor sequential
source install/setup.bash
ros2 launch m_detector load_cloud_rgb.launch.py \
  load_dir:=/absolute/path/to/removal_data is_rgb:=false rviz:=false
```

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `load_dir` | 空 | `pose.txt` 与 `pcd/` 所在的输入根目录 |
| `session_dir` | 空 | RPGO 标准 Session，与 `load_dir` 二选一 |
| `output_dir` | 空 | Session 输入时必填，要求新的外部目录 |
| `is_rgb` | `false` | 输入是否为 RGB，同时影响位姿时间戳单位，不能只按显示颜色选择 |
| `params_file` | 包内 `config/load_config_avia.yaml` | 动态检测器 YAML，launch 将嵌套键展开为 ROS 点号参数 |
| `setting_path` | 包内 `config/config_multi_mapping.yaml` | 单独的 OpenCV FileStorage 算法配置 |
| `rviz` | `true` | 打开 RViz 查看处理过程；批处理使用 `false` |

| 检测 YAML 参数 | 含义 |
| --- | --- |
| `dyn_obj.buffer_delay` | 输入缓存延迟，秒 |
| `dyn_obj.buffer_size` | 输入缓存容量 |
| `dyn_obj.depth_map_dur` / `dyn_obj.max_depth_map_num` | 深度图时间跨度（秒）及保留数量 |
| `dyn_obj.blind_dis` | 最近有效距离，米 |
| `dyn_obj.fov_up` / `dyn_obj.fov_down` / `dyn_obj.fov_left` / `dyn_obj.fov_right` | 检测视场，度，按实际传感器设置 |
| `dyn_obj.points_num_perframe` | 每帧点容量设置 |
| `dyn_obj.cluster_coupled` / `dyn_obj.cluster_future` | 聚类联动和后续聚类处理开关 |
| `dyn_obj.cluster_Voxel_revolusion` | 聚类体素尺度，米，字段保留上游拼写 |

完整阈值见 [检测配置](config/load_config_avia.yaml)。直接 `ros2 run` 时使用
`dyn_obj.buffer_delay` 这样的点号键，不使用 ROS 1 的斜杠键。
Launch 固定本轮 `data_num=1`、`m_num=2`，进行前向、后向两次处理；
旧入口未指定 `output_dir` 时，结果写在输入根目录的 `once_saved/` 与 `twice_saved/`，重跑前应保存需要保留的结果。
