# SessionAlign

统一启动离线会话对齐、Removert 地图更新和 HBA/BALM2 优化。对齐支持 SOLiD、LT-SLAM、LAMM 和 Uni-Mapper。输入格式和算法差异见 [地图对齐实现](../../../docs/2.map_merge.md)。

## 构建

从本仓库内启动 Bash。ROS 安装在其他位置时，先设置 `ROS_SETUP`。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-up-to session_align
source "$WS_DIR/install/setup.bash"
```

## 通用运行

```bash
SESSIONS_DIR="/path/to/session_parent"
REFERENCE="reference"
QUERY="query"
RUN_DIR="$(mktemp -d)"
METHOD="ltslam"  # 或 solid、lamm、uni_mapper

cat > "$RUN_DIR/align.yaml" <<EOF_ALIGN
method: $METHOD
sessions:
  - "$SESSIONS_DIR/$REFERENCE"
  - "$SESSIONS_DIR/$QUERY"
output_dir: "$RUN_DIR/aligned"
EOF_ALIGN

ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

配置首个 Session 为参考会话。LT-SLAM 接受任意父目录下的一对会话。Uni-Mapper 的会话须位于同一父目录。可添加 `algorithm_config` 指定后端参数，Uni-Mapper 传入包含 `config.json` 的目录。LAMM 直接读取原 Session，Uni-Mapper 由合并入口自动启动任务。所有阶段的相对路径以各自传给 `config:=...` 的 YAML 所在目录为准，`output_dir` 应指向尚未存在的目录。 [对齐配置模板](config/align.yaml)

### UrbanNav 参数示例

按算法选择一份 YAML。示例路径以任务文件所在的 `merge/` 为基准，原始 Session 位于其上一级的 `sessions/`。

| 示例 | `algorithm_parameters` 常用设置 |
| --- | --- |
| [SOLiD](config/urbannav/solid.yaml) | R-SOLiD 检索、GICP 验证、变换一致性和图优化 |
| [LT-SLAM](config/urbannav/ltslam.yaml) | ICP 误差与对应距离、候选预算和验证线程 |
| [LAMM](config/urbannav/lamm.yaml) | `features` 调整 BTC 特征，`registration` 调整几何验收和约束权重 |
| [Uni-Mapper](config/urbannav/uni_mapper.yaml) | 输入采样、描述子检索、KISS-Matcher、PCM 和 iSAM2 |

`algorithm_parameters` 覆盖模板或 `algorithm_config` 中对应的字段。`map_voxel_size` 只控制最终 PCD 的导出分辨率。用新参数重新合并时，为 `output_dir` 选择新目录。

## 阶段交接

| Launch | 任务 YAML 的必填字段 | 输出 |
| --- | --- | --- |
| `align.launch.py` | `method`、`sessions`、`output_dir` | 合并 Session |
| `update.launch.py` | `session` 或 `sessions`、`output_dir`；可选 `method` | 更新 Session、`changes/` 和供 BA 使用的 `update.yaml` |
| `ba.launch.py` | `update`、`method`、`output_dir` | `ba.yaml` 和最终地图 |

```text
<Session>/
├── Scans/
├── SCs/
├── SOLiDs/
├── optimized_map.pcd
├── posegraph.g2o
├── optimized_poses.txt
├── odom_poses.txt
├── times.txt
├── session.yaml
├── diagnostics/                  # 合并报告（合并阶段）
└── changes/                      # 变化点云（更新阶段）
```

合并后的帧从零连续编号。`session.yaml` 的 `source_sessions` 记录原 Session 路径、每段帧号范围和对齐状态。合并地图使用对齐后的位姿重建。扫描和兼容的描述子以链接复用，设置 `copy_assets: true` 可复制文件。Removert 根据清单重新读取参与更新的源会话，因此运行地图更新前需保留原 Session 路径。旧目录名 `SCDs/` 和旧图文件名仍可作为输入。

合并和更新 Session 均输出标准文件 `posegraph.g2o`，可作为下一次对齐的输入。
图节点使用当前优化位姿，来源图边保留测量与信息矩阵，仅重编号，不在不同来源的拼接边界自动添加里程计边。
SOLiD 新版诊断 CSV 保存跨会话配准变换，导出时保留被接收的实际测量。
旧 CSV 没有测量变换时，由已对齐位姿重建对应约束；未提供跨会话因子的其他后端使用对齐位姿建立连接约束。
这些重建项会在图文件注释和清单的 `posegraph` 统计中标明，不等同于原始配准测量。
来源图本身缺失时，按该来源的轨迹重建内部相邻约束。
读取时优先 `posegraph.g2o`，仍兼容 `singlesession_posegraph.g2o`；新合并输出不再使用旧文件名。

合并结果保留各来源的原始时间戳，允许来源边界发生时钟回跳；再次对齐时按清单中的来源帧范围递归检查，
每个原始会话内部仍要求时间戳不递减，不通过改写时间戳掩盖错误。

### 运行更新

```bash
cat > "$RUN_DIR/update.yaml" <<EOF_UPDATE
session: "$RUN_DIR/aligned"
query: "$QUERY"
output_dir: "$RUN_DIR/updated"
algorithm_parameters:
  keyframe_gap: 3
  sequence_vfov: 50.0
  downsample_voxel_size: 0.10
EOF_UPDATE

ros2 launch session_align update.launch.py config:="$RUN_DIR/update.yaml"
```

合并与更新完成后默认打开 Iridescence，追加 `visualize:=false` 可关闭。BA 使用 RViz，追加 `rviz:=false` 可关闭。更新参数及注释见 [update.yaml](config/update.yaml)。旧对齐清单仍可以通过任务里的 `alignment` 字段传入 Removert。

### 选择地图更新方法

`update.launch.py` 使用任务中的 `method` 选择更新算法：`removert`（省略时的默认值）、`elitepp`、`m_detector`、`hmm_mos` 或 `erasor`。五种方法任选一种，不需要依次执行。所有路径相对于任务 YAML；输出必须是新目录。

| method | 输入和处理方式 | 参数来源 |
| --- | --- | --- |
| `removert` | 已合并 `session`；参考 + 一个 `query`，多查询须指定 | `params_file` ROS 参数文件 + `algorithm_parameters` |
| `elitepp` | `sessions` 按列表顺序配准、清理并累计；也可传 `session`，合并输入会递归展开原始来源并重新配准 | `algorithm_parameters.registration`、`dor.stats`、`dor.classify`、`seed` |
| `m_detector` | 一个原始或已合并 `session`；合并输入按来源拆分时间序列，保留公共位姿后各自双向清理，再累计静态地图 | `params_file` 检测参数 + `algorithm_parameters.dyn_obj`；`algorithm_config` 为 OpenCV 配置 |

ELitePP 直接处理原始 A、B、C，无需先运行 align：

```yaml
method: elitepp
sessions:
  - sessions/session-A
  - sessions/session-B
  - sessions/session-C
output_dir: updated_elitepp
algorithm_parameters:
  registration: {}
  dor:
    stats: {}
    classify: {}
```

M-detector 不负责跨会话配准；多会话应传已对齐的合并 Session，不能把互不对齐的 A/B/C 直接累积：

```yaml
method: m_detector
session: aligned2
output_dir: updated_m_detector
algorithm_parameters:
  dyn_obj:
    fov_up: 38.6
    fov_down: -38.6
    fov_left: 34.0
    fov_right: -34.0
```

上面的视场仅是模板起点，按实际传感器调整。分别保存为自己的任务 YAML，再任选一个运行：

```bash
ros2 launch session_align update.launch.py config:=/absolute/path/to/update_elitepp.yaml
ros2 launch session_align update.launch.py config:=/absolute/path/to/update_m_detector.yaml
```

ELitePP 需安装到运行 ROS launch 的同一 Python 环境：在工作区根目录运行 `python3 -m pip install -e src/Lifelong/ELitePP`。M-detector 需编译 `m_detector` 包。完整任务模板：[Removert](config/update.yaml)、[ELitePP](config/update_elitepp.yaml)、[M-detector](config/update_m_detector.yaml)。

五种方法都导出标准 Session（`optimized_map.pcd`、位姿、来源清单）、`changes/` 和结果 `update.yaml`，完成后使用同一个全量查看器。ELitePP 的原生累计结果与体素统计保存在 `elitepp/`；删除层表示最后一次融合删除点，非历史删除并集。M-detector 原生结果保存在 `m_detector/<来源名>/`；删除层通过各帧输入与最终保留点对应计算，包含动态分类及其他被检测器丢弃的点，不等于纯运动物体真值。

BA 同样引用输出的 `update.yaml`。新方法的 `stable_frames/` 是按各后端静态几何筛选的原始传感器观测（保留强度），不等同于 Removert 的双侧稳定性定义。`stable_max_distance_m`、`stable_min_points` 可在 `algorithm_parameters` 中设置；默认距离分别为 ELitePP `0.20` m、M-detector `0.001` m，默认最少 30 点。BA 后按修正位姿重建这些静态观测；Removert 则沿用原来的重新变化检测流程。

### HMM-MOS 与 ERASOR

更新任务可设置 `method: hmm_mos` 或 `method: erasor`，`session` 指向单个原始或已对齐的合并 Session。它们不执行跨会话配准，不接受多个独立未对齐 Session 的列表。合并来源会递归展开，保留公共位姿，每个来源通过独立 OpenLMM runtime 的公开 ROS action 执行完整提交流程，禁用额外回环因子，并校验输出位姿未被改变。无需修改 OpenLMM 核心或插件 ABI。

配置和命令示例见 [中文 Quickstart](../../../README_CN.md#3-动态点移除与地图更新)。模板：[HMM-MOS](config/update_hmm_mos.yaml)、[ERASOR](config/update_erasor.yaml)。需已构建 `open_lmm` 和 `open_lmm_ros`，相应插件由工作区 `colcon.meta` 默认启用。

算法覆盖字段为 `algorithm_parameters.dynamic_remover`、`data_loader`、`map_server`。可选 `algorithm_config` 是包含 `config.json` 的目录，所有配置引用须在目录内；不使用 ROS `params_file`。方法、输入格式、执行顺序、`replace_intensity: false` 固定由适配器设置，避免动态标签显示模式把动态点保留在静态地图中。

结果保存标准地图、删除诊断层、BA 静态观测，以及 `hmm_mos/` 或 `erasor/` 下的原生结果和配置。诊断层标为 `Not represented in static map`，通过原始点与本来源静态地图的几何距离构建，不是原生逐点动态标签；量程裁剪、体素化均可能使点进入该层。`stable_max_distance_m` 默认 `0.35` m，也用于 BA 观测筛选；默认最少 30 点，输入观测强度保留。两种方法仍会执行原生算法和保存阶段的体素采样，调低显示体素不能恢复已采样的点。原生提交快照保持原样，适配器生成的任务配置在结果目录重定位后可使用。

### 查看结果

运行 ROS 2 的 Python 环境需要安装 `pyridescence`。原始、合并和更新 Session 均使用相同入口。

```bash
ros2 launch session_align view.launch.py session:="$RUN_DIR/aligned" voxel_size:=0.5
ros2 launch session_align view.launch.py session:="$RUN_DIR/updated" voxel_size:=0.5
```

可以在启动时直接指定着色方式，适用于原始、合并和更新 Session：

```bash
ros2 launch session_align view.launch.py session:=./maps/LiLOC/aligned2 voxel_size:=0.0 color_by:=height
ros2 launch session_align view.launch.py session:=./maps/LiLOC/aligned2 voxel_size:=0.0 color_by:=intensity
```

查看器按源会话分色绘制轨迹，并读取更新 Session 清单中列出的变化图层。控制面板的 `Color by` 可选择 `Layer / Session`（图层颜色）、`Intensity`（强度）或 `Height (Z)`（地图系高度）；标量颜色按每个图层的 2%–98% 分位范围映射，缺失强度的图层显示灰色，混合文件中缺失的强度按零处理。`voxel_size` 大于零时沿用预览点数限制，`0.0` 加载完整的已保存点云。

<a id="parameters"></a>
## 各阶段执行与参数说明

从工作区根目录加载 `source install/setup.bash`，准备实际任务 YAML 后依次运行：

```bash
ros2 launch session_align align.launch.py config:=/absolute/path/to/align.yaml visualize:=false
ros2 launch session_align update.launch.py config:=/absolute/path/to/update.yaml rviz:=false
ros2 launch session_align ba.launch.py config:=/absolute/path/to/ba.yaml rviz:=false
```

每一步成功后，再把其输出清单路径填入下一步的任务配置；不要把输入任务 YAML 当作结果清单。

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `config` | 必填 | 对应阶段的任务 YAML 路径 |
| `align.launch.py` / `update.launch.py` 的 `visualize` | `true` | 对齐完成后打开 Iridescence。旧命令的 `rviz:=false` 仍可关闭预览 |
| `ba.launch.py` 的 `rviz` | `true` | 是否启动 RViz |
| `voxel_size` / `scan_stride` | `0.2` m（update 为 `0.0`，全量） / `1` | Iridescence 的显示体素尺寸和扫描步长，适用于对齐后预览及 `view.launch.py` |
| `point_size` / `alpha` | `1.0` px / `0.45` | 点云初始大小与透明度，运行时可在 Iridescence 中调整 |
| `view.launch.py` 的 `session` / `alignment` / `update` | 均为空 | 单个 Session 目录、对齐结果清单或地图更新结果清单，三选一 |

| 任务 YAML 参数 | 阶段/默认值 | 含义 |
| --- | --- | --- |
| `output_dir` | 三阶段必填 | 新结果目录，相对路径以任务 YAML 所在目录为基准 |
| `method` | align 必填 | `solid`、`ltslam`、`lamm` 或 `uni_mapper` |
| `sessions` | align 必填 | Session 目录列表，第一项为参考 |
| `algorithm_config` | align 可选 | 后端配置路径，Uni-Mapper 使用 JSON 配置目录 |
| `algorithm_parameters` | align / update 可选 | 在任务 YAML 中覆盖后端参数。同名字段优先于 `algorithm_config` 或 `params_file` |
| `session` / `sessions` | update | 按更新方法指定一个 Session 或 ELitePP 顺序来源列表；Removert 兼容 `alignment` 清单 |
| `method` | update，`removert` | `removert`、`elitepp`、`m_detector`、`hmm_mos` 或 `erasor` |
| `copy_assets` | align / update，`false` | 复制扫描和描述子 |
| `map_voxel_size` | align，`0.2` m | 合并地图保存体素分辨率 |
| `query` | update 可选 | 指定参与本次更新的查询会话，多查询时须明确选择 |
| `params_file` | update 可选 | Removert 原生 ROS 参数 YAML |
| `update` | BA 必填 | 更新结果目录中的 `update.yaml` |
| `method` | BA 必填 | `hba` 或 `balm2` |
| `min_points` | BA，`1` | 参与优化的稳定扫描最少点数，按原始稳定观测数筛选 |
| `stride` | BA，`1` | 对筛选后的帧序列每隔 N 帧取一帧 |
| `hba_layers` | BA，`2` | HBA 层数，仅 HBA 使用，每层至少需 10 个位姿 |
| `threads` | BA，`4` | HBA 工作线程设置 |
| `voxel` | BA，`2.0` | BALM2 平面关联的初始体素尺寸，米，不是最终地图保存分辨率 |
| `visualization` | BA，`after` | `after` 显示最终对比；`live` 仅 BALM2 支持 |

该统一入口目前没有透传独立 HBA 的三个采样 Launch 参数。
单 Session、长序列 HBA 及其内存配置见 [HBA](../../BA/HBA/README.md#parameters)。
对齐算法参数分别见 [SOLiD](../../Descriptor/SOLID/README.md#parameters)、
[LT-SLAM](../LT-Mapper/ltslam/README.md#parameters)，更新算法参数见
[Removert](../LT-Mapper/ltremovert/README.md#parameters)。
