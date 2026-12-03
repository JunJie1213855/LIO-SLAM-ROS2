# LAMM 处理 ELite ParkingLot

本页针对 `/home/ros/dataset/ELite` 的 `01`—`04` 会话。
抽查单帧约 3.9—5.0 万点；轨迹相邻关键帧中位间距约 1.3—1.5 m。
点云比当前 Unitree Session 更密，可用于进一步测试几何描述子匹配，
但尚未验证真实对齐效果。

已准备 `01+02` 双会话和四会话两组独立目录。保留全部 2736 帧，
PCD 使用软链接；KITTI 位姿转换为 LAMM 的 TUM 行格式。
没有导入 ELite、SOLiD 或其他程序估计的跨会话对齐结果。
本轮真实合并由用户执行。

## 一、设置环境

开始前关闭旧的 LAMM RViz，避免不同结果发布在同一话题上。

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export RUN="$WS/maps/lamm_elite_20261203_225029"
source "$WS/install/setup.bash"
```

当前安装已包含角点抑制、坐标变换、少量匹配统计与并发候选检索修正，
以及完整地图常驻、轨迹、起终点 TF 和自动居中显示。

## 二、先运行 01+02

```bash
export TEST="$RUN/pair_01_02"
ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$TEST" data_num:=2 is_body:=true \
  setting_path:="$TEST/algorithm.yaml" rviz:=false
```

两段共 1370 帧，编号 `0` 对应原始 `01`，`1` 对应原始 `02`。
处理完成后检查连通性：

```bash
rg 'Subgraph size|final add loop constraint' "$TEST/pose_correct/multi_graph.txt"
```

应有有效跨会话约束，并形成 `Subgraph size: 1`。
连通性是必要条件，仍需检查共同结构的重合程度。

## 三、查看双会话结果

```bash
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$TEST" load_dir:="$TEST" data_num:=2 \
  is_rgb:=false is_body:=true display_voxel_size:=0.4 \
  setting_path:="$TEST/algorithm.yaml" rviz:=true
```

`display_voxel_size:=0.4` 在累积前对每帧修正点云做 0.4 m 体素降采样，
随后仍按查看器原有规则每隔一个点取样。它降低显示和 `result.pcd` 的点数，
不修改匹配、位姿或轨迹。它不是对整张地图只做一次全局体素降采样。
设置为 `0.0` 可保留此前显示密度，但这些记录的点数较多，建议先使用 0.4。

界面为黑底、青色/橙色会话点云、细轨迹和起终点 TF；
图未连接时标红 `UNALIGNED`，处理后保留显示，关闭 RViz 时退出。

输出：`pose_correct/0.txt`、`1.txt` 以及查看器生成的 `result.pcd`。

## 四、再运行四会话

先关闭双会话 RViz，再使用独立目录：

```bash
export TEST="$RUN/all_01_04"
ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$TEST" data_num:=4 is_body:=true \
  setting_path:="$TEST/algorithm.yaml" rviz:=false
```

完成后检查 `multi_graph.txt`，再查看：

```bash
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$TEST" load_dir:="$TEST" data_num:=4 \
  is_rgb:=false is_body:=true display_voxel_size:=0.4 \
  setting_path:="$TEST/algorithm.yaml" rviz:=true
```

四段分别为 703、667、652、714 帧，共 2736 帧。
输出轨迹为 `pose_correct/0.txt`—`3.txt`；两组实验互不覆盖。

## 五、配置与边界

- 按项目户外几何配置准备初始参数：0.4 m 扫描降采样、3 帧累积，
  最多 150 个角点、10 个三角形近邻；跨会话输入使用 `skip_near_num: 0`。
- `is_body:=true` 表示输入是局部点云；配置外参为单位变换，位姿直接对应输入扫描。
- 原数据没有真实时间戳；格式适配使用 `源帧序号 × 0.1 s` 的合成时间。
  `truth/` 只是估计位姿和纳秒时间载体，不能视为独立真值。
- 没有保证这组初始参数可以合并 ParkingLot，也没有给出真实数据精度结论。
  若失败，先检查 `debug.txt` 的特征、候选计数和几何验证记录，再决定调整哪一层。
- LAMM 的动态点去除是独立的 M-detector 流程；上述命令只进行地图合并和结果查看。

OpenLMM 的独立配置与 ROS 2 接口见 [OpenLMM ROS 指南](../../uni-mapper/ros/README.md)。
