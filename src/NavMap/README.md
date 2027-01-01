# NavMap 两种建图方案

| 功能包 | 输入与后端 | 输出 | Airy 启动入口 |
| --- | --- | --- | --- |
| [navmap_ros](OccMap2D/navmap_ros/README.md) | LIO 或 RPGO 优化关键帧 → OctoMap → OccMap2D | UGV /map、UAV /mapUAV、高度和坡度 | `ros2 launch navmap_ros robosense_airy.launch.py mode:=rpgo map_view:=ugv` |
| [terrain_slam_ros](terrain_slam_ros/README.md) | SuperLIO → 地形投影 → slam_toolbox | /navmap/scan、/navmap/cloud_2d、/navmap/traversability、/map | `ros2 launch terrain_slam_ros terrain_slam.launch.py` |

两个功能包分别管理 config、launch、rviz 和 test。原有 mapconversion_msgs 是第一套方案的消息接口。仅编译直投方案用 `colcon build --packages-select terrain_slam_ros`。两套方案都提供 /map，分别运行或用不同 ROS_DOMAIN_ID 对比。

在已构建 SuperLIO 和 RPGO 的工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select mapconversion_msgs navmap_ros terrain_slam_ros
source install/setup.bash
```

选用表中一条命令启动，随后在另一终端播放 Airy 数据：

```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/ros/dataset/Robosense/robosenseAiry-slamtoolbox --clock --rate 0.5
```
