# solid_ros：独立描述子录制与在线闭环

在工作区根目录加载环境，选择与前端外参、话题匹配的配置后运行：

```bash
source install/setup.bash
ros2 launch solid_ros solid.launch.py \
  config:=/absolute/path/to/solid.yaml \
  cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom \
  save_dir:=/absolute/path/to/new_session use_sim_time:=true rviz:=false
```

各 Launch 参数默认值、点云坐标、关键帧、描述子及闭环 YAML 含义见
[SOLiD 执行参数](../../../README.md#parameters)。
正常退出后保存完整 Session。当前统一流程使用 RPGO 录制，避免在同一 TF 链同时运行两个校正后端。
