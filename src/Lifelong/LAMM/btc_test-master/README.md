# btc_loop — ROS 2 multi-session map merging

This package builds two offline executables: `rgb_multi_mapping` merges
PCD/pose sessions with geometric descriptors and GTSAM optimization;
`load_cloud_show` displays the corrected scans and writes `result.pcd`.

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export DATASET=/absolute/path/to/lamm_sessions
export LAMM_CONFIG="$WS/src/Lifelong/LAMM/btc_test-master/config/merge_outdoor.yaml"
source /opt/ros/humble/setup.bash
cd "$WS"
colcon build --packages-select btc_loop --executor sequential
source "$WS/install/setup.bash"

ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$DATASET" data_num:=2 is_body:=true \
  setting_path:="$LAMM_CONFIG" icp_threshold:=0.3 rviz:=true
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$DATASET" load_dir:="$DATASET" data_num:=2 \
  is_body:=true is_rgb:=false setting_path:="$LAMM_CONFIG" rviz:=true
```

Use `rviz:=false` for batch processing. See the [LAMM README](../README.md)
for dependencies, scan numbering, pose format, coordinate conventions and
algorithm configuration. The commented starting configuration is
[`config/merge_outdoor.yaml`](config/merge_outdoor.yaml); parameter meanings and
portable experiment commands are explained in the
[LAMM configuration guide](../README.md#合并配置文件与参数说明).
The example uses local-frame scans (`is_body:=true`); use `false` for scans
already in the session map frame. The result viewer uses `viewer.rviz`.

<a id="parameters"></a>
## ROS 2 执行参数说明

上方给出合并及结果导出的命令，两条入口共用算法配置与坐标约定。
`setting_path` 是 OpenCV FileStorage YAML，不能作为 ROS `--params-file` 使用。

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `root_dir` | 必填 | LAMM 输入根目录，包含 `0/1.pcd`、`0.txt` 等；合并结果写入其 `pose_correct/` |
| `data_num` | `2` | 会话数量，按 LAMM 连续编号读取 |
| `is_body` | `false` | `true` 表示输入扫描为局部系，需要对应位姿变换；合并与查看保持一致 |
| `setting_path` | 各 launch 的包内模板 | 几何描述子、外参等 OpenCV YAML；推荐明确指定 `merge_outdoor.yaml` |
| `rviz` | `true` | 是否打开 RViz |
| `rgb_multi_mapping` 的 `icp_threshold` | `0.3` | 几何匹配得分下限，**越大越严格**，不是 ICP 误差上限 |
| `load_cloud` 的 `load_dir` | 必填 | 原位姿及 `pose_correct/<会话编号>.txt` 所在根目录 |
| `load_cloud` 的 `is_rgb` | `false` | `true` 读取 RGB；`false` 读取几何并按会话着色 |
| `load_cloud` 的 `display_voxel_size` | `0.0` | 显示/导出前逐扫描体素采样尺寸，米；`0` 关闭该步，仍保留原算法隔点取样 |

`load_cloud` 导出 `<root_dir>/result.pcd`；`rviz:=false` 时完成后退出。
算法字段如 `ds_size`、`sub_frame_num`、`candidate_num`、`similarity_threshold`
见 [LAMM 配置与参数表](../README.md#合并配置文件与参数说明)。
导出的全局 PCD 用 [Open3D](../../../../docs/6.visualization.md) 全量显示。
