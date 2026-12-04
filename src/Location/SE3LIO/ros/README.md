# se3_lio：本工作区 ROS 2 入口

从工作区根目录加载环境并运行：

```bash
source install/setup.bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/nclt.yaml" \
  use_sim_time:=true rviz:=false
```

`config` 指定 ROS 参数 YAML，`use_sim_time` 选择 `/clock`，`rviz` 控制显示窗口。
完整默认值、雷达读取器、外参 `t_exts/R_exts`、采样与地图参数见
[SE(3)-LIO 参数说明](../README.md#parameters)。
构建及其他数据集配置见 [SE(3)-LIO README](../README.md)。
