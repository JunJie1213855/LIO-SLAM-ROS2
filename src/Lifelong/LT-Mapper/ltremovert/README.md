# LT-Removert

ROS 2 包名为 `removert`。变化检测与稳定观测导出见 [实现说明](../../../../docs/3.lifelong_removert.md)。

## 构建

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select removert
source "$WS_DIR/install/setup.bash"
```

## 通用运行

已有 SessionAlign 清单时，使用下列命令。输出目录应尚不存在。

```bash
ALIGNMENT_FILE="/path/to/aligned/alignment.yaml"
REMOVERT_CONFIG="/path/to/removert.yaml"
UPDATE_DIR="/path/to/new/updated"

RUN_DIR="$(mktemp -d)"
cat > "$RUN_DIR/update.yaml" <<EOF
alignment: "$ALIGNMENT_FILE"
params_file: "$REMOVERT_CONFIG"
output_dir: "$UPDATE_DIR"
EOF
ros2 launch session_align update.launch.py config:="$RUN_DIR/update.yaml"
```

统一入口需要已构建的 `session_align` 包。RViz 默认展示更新地图和分类点云，追加 `rviz:=false` 可仅运行地图更新。请按实际数据配置雷达视场、参考会话帧范围和 `keyframe_gap`。对齐清单包含多个查询会话时，在任务 YAML 中用 `query` 指定会话名。 [Removert 参数模板](config/params_ltmapper.yaml)

成功后将 `$UPDATE_DIR/update.yaml` 交给 BA。这个文件与传入 launch 的任务 YAML 同名，它记录保存的稳定扫描和逐帧位姿。 [BA 运行示例](../../../../docs/quickstart.md#用-removert-更新地图再运行-ba)

## 原生 ROS 2 启动

也可以在原生 ROS 参数 YAML 中指定两个扫描目录、对应位姿、传感器外参及输出目录，再使用以下入口。

```bash
NATIVE_CONFIG="/path/to/native_removert.yaml"
ros2 launch removert run_ltmapper.launch.py params_file:="$NATIVE_CONFIG" rviz:=true
```

<a id="parameters"></a>
## 参数说明

统一入口的任务字段见 [SessionAlign](../../SessionAlign/README.md#parameters)。
原生入口 `run_ltmapper.launch.py` 接受 `params_file`（默认包内 `config/params_ltmapper.yaml`）
和 `rviz`（默认 `false`），算法设置位于该 ROS 参数 YAML 中：

| YAML 参数 | 模板值 | 含义 |
| --- | --- | --- |
| `central_sess_scan_dir` / `query_sess_scan_dir` | 示例路径 | 参考、查询会话的局部扫描目录 |
| `central_sess_pose_path` / `query_sess_pose_path` | 示例路径 | 已在同一地图系的 KITTI 12 列位姿文件 |
| `isScanFileKITTIFormat` | `false` | `false` 读取 PCD，`true` 读取 KITTI 二进制扫描 |
| `ExtrinsicLiDARtoPoseBase` | 4×4 单位阵 | LiDAR 到位姿机体系的行优先变换；传感器位姿配传感器扫描时为单位阵 |
| `save_pcd_directory` | 示例路径 | 清理结果与稳定扫描的输出根目录 |
| `saveMapPCD` / `saveCleanScansPCD` | `true` / `true` | 保存地图与逐帧清理扫描；后续 BA 需要稳定观测 |
| `sequence_vfov` / `sequence_hfov` | `50` / `360` | 传感器总垂直、水平视场，度 |
| `start_idx` / `end_idx` | `0` / `100` | 参与处理的帧索引范围，按实际帧数设置 |
| `use_keyframe_gap` / `keyframe_gap` | `true` / `1` | 是否启用隔帧处理及帧间隔 |
| `remove_resolution_list` / `revert_resolution_list` | `[2.5]` / `[2.2]` | 去除、恢复阶段的距离图分辨率倍率，相对 1° 网格，不是米 |
| `downsample_voxel_size` | `0.05` | 点云采样体素尺寸，米 |
| `num_nn_points_within` | `2` | 判定静态支持所需近邻数，增大更严格 |
| `dist_nn_points_within` | `0.01` | 静态支持近邻距离门槛，米，减小更严格 |
| `num_omp_cores` | `16` | 距离图投影等 OpenMP 步骤的线程数 |
| `rimg_color_min` / `rimg_color_max` | `0` / `20` | 距离图显示色标范围，米，不改变判定阈值 |

通过 SessionAlign 调用时，会按对齐清单填写扫描、位姿、外参和输出路径。
`params_file` 用于提供算法尺度、视场及筛帧设置，不应覆盖清单中的会话关系。
