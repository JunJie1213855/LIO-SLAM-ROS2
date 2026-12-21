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

地图更新统一入口还可选择 `method: elitepp` 或 `method: m_detector`，见 [更新方法选择](../../SessionAlign/README.md#选择地图更新方法)。本文说明 Removert。

## 两种配置与入口

任选一种入口即可：统一入口使用任务文件 `update.yaml`，自动读取合并 Session 并生成供 BA 使用的结果清单；原生入口使用 ROS 参数文件 `params_ltmapper.yaml`，需要手动指定两侧扫描与对齐位姿。

`central` 是参考侧，`query` 是本次用于比较和更新的查询侧，通常对应已有地图和新采集。两侧扫描保持传感器局部坐标，位姿必须已对齐到同一个地图坐标系。Removert 不负责会话配准。

## 方式一：通过 update.yaml 运行统一流程

先构建统一入口并加载环境：

```bash
source /opt/ros/humble/setup.bash
colcon build --executor sequential --packages-up-to session_align
source install/setup.bash
```

例如任务目录包含以下文件，`aligned2/` 是 SessionAlign 的合并输出：

```text
run/
├── aligned2/session.yaml
├── aligned2/optimized_poses.txt
├── update.yaml                 # 手动编写的输入任务
└── updated/                    # 运行后生成，启动前不能存在
    └── update.yaml             # 自动生成的结果清单，交给 BA
```

将以下内容保存为 `run/update.yaml`：

```yaml
method: removert  # 可省略，默认使用 Removert
session: aligned2
output_dir: updated
# query: session-C
copy_assets: false
algorithm_parameters:
  sequence_vfov: 50.0
  sequence_hfov: 360.0
  keyframe_gap: 3
  downsample_voxel_size: 0.10
  num_nn_points_within: 2
  dist_nn_points_within: 0.04
  num_omp_cores: 4
  stable_max_distance_m: 0.20
  stable_min_points: 30
```

路径相对于任务 YAML 所在目录，也可使用绝对路径；YAML 不展开 `$RUN_DIR` 等 shell 变量。视场参数按实际雷达设置。扫描、位姿和输出路径由统一入口自动填写，无需在任务中重复指定。

`query` 如何选择取决于合并方式：

- **A+B→AB，再 AB+C→aligned2**：参考侧是合并 Session AB，查询侧只有 C，可以省略 `query`。
- **一次输入 A、B、C→aligned2**：参考侧是 A，查询有 B、C，必须填写 `query: session-C` 或 `query: session-B`。名字以 `aligned2/session.yaml` 的 `source_sessions` 为准。

一次更新只处理参考与所选查询；一次合并 A、B、C 后选择 C，不会同时执行 A 与 B 的更新。

```bash
ros2 launch session_align update.launch.py config:=/absolute/path/to/run/update.yaml
# 无需预览时
ros2 launch session_align update.launch.py config:=/absolute/path/to/run/update.yaml visualize:=false
```

上面两个命令任选一个，不能对同一个输出目录重复运行。统一入口默认使用 Iridescence 全量加载已保存的更新地图和变化图层，不做显示体素降采样，也不限制为每层 15 万点。可追加 `voxel_size:=0.2` 使用轻量预览；重新查看已有结果时使用 `ros2 launch session_align view.launch.py session:=/absolute/path/to/updated voxel_size:=0.0`。这里的全量指已保存结果中的全部有效点，无法恢复算法处理时已经去除或降采样的点。旧参数 `rviz:=false` 也可关闭预览。

成功后生成更新 Session、变化点云、稳定扫描和 `updated/update.yaml`。BA 任务的 `update` 字段应指向这个**结果清单**，不是输入任务 `run/update.yaml`。原始 Session 路径必须保留，统一入口会通过来源清单读取扫描。旧结果也可用 `alignment: /path/to/alignment.yaml` 代替 `session`。

### 默认参数与自定义参数文件

任务没有列出的算法参数仍会使用：统一入口默认读取已安装 `removert` 包中的 `config/params_ltmapper.yaml`，再用 `algorithm_parameters` 覆盖同名值。完整任务模板见 [update.yaml](../../SessionAlign/config/update.yaml)。

需要使用自己的完整原生配置时：

```yaml
session: aligned2
output_dir: updated_custom
params_file: my_removert.yaml
algorithm_parameters:
  keyframe_gap: 3
```

`my_removert.yaml` 使用下一节的 ROS 参数格式。参数应用顺序为：

1. 读取 `params_file`；未指定时读取安装包内的模板。
2. 未指定 `params_file` 时，自动设置 `start_idx: 0`、`end_idx: 参考帧数减一`、`num_omp_cores: 4`。
3. 应用 `algorithm_parameters`，覆盖同名算法参数。
4. 自动填写两侧扫描、对齐位姿、输出目录，并固定 PCD 输入、单位外参、稳定观测导出和处理后退出。

显式指定 `params_file` 时，其中已有的 `start_idx` / `end_idx` 会保留。例如直接复制模板中的 `end_idx: 100`，只会选择参考侧到第 100 帧；请按实际帧数修改，或在 `algorithm_parameters` 中覆盖。默认参数文件来自安装目录；修改源码模板后需确认安装配置已同步。

## 方式二：通过 params_ltmapper.yaml 直接运行原生节点

复制 [原生模板](config/params_ltmapper.yaml)，在副本中修改路径与参数：

```bash
cp src/Lifelong/LT-Mapper/ltremovert/config/params_ltmapper.yaml /absolute/path/to/native_removert.yaml
```

以下为核心配置示例，路径使用实际绝对路径。参考侧假设有 500 帧，因此末帧为 499；实际使用时替换该值。

```yaml
/**:
  ros__parameters:
    isScanFileKITTIFormat: false
    central_sess_scan_dir: /data/sessions/session-A/Scans/
    central_sess_pose_path: /data/aligned_poses/session-A.txt
    query_sess_scan_dir: /data/sessions/session-C/Scans/
    query_sess_pose_path: /data/aligned_poses/session-C.txt
    save_pcd_directory: /data/updated_native/
    saveMapPCD: true
    saveCleanScansPCD: true
    ExtrinsicLiDARtoPoseBase: [1.0, 0.0, 0.0, 0.0,
                             0.0, 1.0, 0.0, 0.0,
                             0.0, 0.0, 1.0, 0.0,
                             0.0, 0.0, 0.0, 1.0]
    start_idx: 0
    end_idx: 499
    use_keyframe_gap: true
    keyframe_gap: 3
    sequence_vfov: 50.0
    sequence_hfov: 360.0
    downsample_voxel_size: 0.10
    num_nn_points_within: 2
    dist_nn_points_within: 0.04
    num_omp_cores: 4
```

两个位姿文件为 KITTI 格式，每行 12 个数，表示公共地图系下的 3×4 位姿，与各自扫描逐帧对应。不要直接使用尚未对齐的两个原始轨迹。统一合并文件 `optimized_poses.txt` 包含多个来源的轨迹，不能把整个文件同时填给两侧；需要按清单中的来源帧范围分别提取，或使用方式一自动完成。

```bash
source install/setup.bash
ros2 launch removert run_ltmapper.launch.py \
  params_file:=/absolute/path/to/native_removert.yaml rviz:=true
```

原生 launch 的 `rviz` 默认是 `false`。省略 `params_file` 时使用安装包内的模板，其中 `/data/ltmapper/...` 是占位路径，必须先配置。原生入口不读取统一任务 `session` / `query` 字段，也不会生成 SessionAlign 的标准结果清单；需要接统一 BA 流程时使用方式一。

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
| `start_idx` / `end_idx` | `0` / `100` | 参考侧帧索引范围，零基且包含末帧，按实际帧数设置 |
| `use_keyframe_gap` / `keyframe_gap` | `true` / `1` | 是否启用隔帧处理及帧间隔 |
| `remove_resolution_list` / `revert_resolution_list` | `[2.5]` / `[2.2]` | 原生配置保留项；当前地图更新链路固定使用 2.5 倍投影倍率 |
| `downsample_voxel_size` | `0.05` | 点云采样体素尺寸，米 |
| `num_nn_points_within` | `2` | 判定静态支持所需近邻数，增大更严格 |
| `dist_nn_points_within` | `0.01` | 近邻平均平方距离阈值，m²；0.04 对应 0.2 m RMS，减小更严格 |
| `num_omp_cores` | `16` | 距离图投影等 OpenMP 步骤的线程数 |
| `rimg_color_min` / `rimg_color_max` | `0` / `20` | 距离图显示色标范围，米，不改变判定阈值 |

通过 SessionAlign 调用时，会按对齐清单填写扫描、位姿、外参和输出路径。
`params_file` 用于提供算法尺度、视场及筛帧设置，不应覆盖清单中的会话关系。
