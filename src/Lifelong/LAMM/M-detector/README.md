# m_detector：离线动态点双向清理

输入与 LAMM 多会话合并分开：`load_dir` 下需要 `pose.txt` 和从 `pcd/1.pcd` 开始的扫描。
`is_rgb=false` 时位姿时间戳使用纳秒，`is_rgb=true` 时使用秒。
完整数据准备见 [LAMM 指南](../README.md#moving-object-removal)。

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
| `load_dir` | 必填 | `pose.txt` 与 `pcd/` 所在的输入根目录 |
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
结果写在输入根目录的 `once_saved/` 与 `twice_saved/`，重跑前应保存需要保留的结果。
