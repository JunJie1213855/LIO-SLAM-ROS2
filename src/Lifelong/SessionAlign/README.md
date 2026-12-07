# SessionAlign

统一启动离线会话对齐、Removert 地图更新和 HBA/BALM2 优化。对齐支持 SOLiD 和 LT-SLAM。输入格式和算法差异见 [地图对齐实现](../../../docs/2.map_merge.md)。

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
METHOD="ltslam"  # 也可用 solid

cat > "$RUN_DIR/align.yaml" <<EOF_ALIGN
method: $METHOD
sessions:
  - "$SESSIONS_DIR/$REFERENCE"
  - "$SESSIONS_DIR/$QUERY"
output_dir: "$RUN_DIR/aligned"
EOF_ALIGN

ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

配置首个 Session 为参考会话。可添加 `algorithm_config` 指定后端参数。所有阶段的相对路径以各自传给 `config:=...` 的 YAML 所在目录为准，`output_dir` 应指向尚未存在的目录。 [对齐配置模板](config/align.yaml)

## 阶段交接

| Launch | 任务 YAML 的必填字段 | 输出清单 |
| --- | --- | --- |
| `align.launch.py` | `method`、`sessions`、`output_dir` | `<output_dir>/alignment.yaml` |
| `update.launch.py` | `alignment`、`output_dir` | `<output_dir>/update.yaml` |
| `ba.launch.py` | `update`、`method`、`output_dir` | `<output_dir>/ba.yaml` |

地图更新的 `alignment` 指向对齐清单，BA 的 `update` 指向地图更新产出的清单。任务 YAML 用于传入参数，结果目录中的同名清单用于阶段交接。 [地图更新模板](config/update.yaml) · [BA 模板](config/ba.yaml)

对齐完成后打开 Iridescence，关闭窗口即可结束 launch。用 `visualize:=false` 只执行对齐。地图更新和 BA 使用 RViz，追加 `rviz:=false` 可关闭。BALM2 任务可设置 `visualization: live` 查看迭代，HBA 使用 `after`。 [完整串联示例](../../../docs/quickstart.md#用-removert-更新地图再运行-ba)

## 查看已有 Session、对齐或地图更新结果

在运行 ROS 2 的 Python 环境安装 `pyridescence`（`python3 -m pip install pyridescence`）。单段查看使用 Session 的 `Scans/` 和 `optimized_poses.txt`，叠加查看使用 `alignment.yaml` 中记录的对齐位姿。

```bash
ros2 launch session_align view.launch.py session:="$SESSIONS/session-1"
ros2 launch session_align view.launch.py alignment:="$RUN/aligned/alignment.yaml"
ros2 launch session_align view.launch.py update:="$RUN/updated/update.yaml" voxel_size:=0.7
```

查看已完成的地图更新时，可分别开关保留地图、高动态移除点和 Strong ND 移除点。`voxel_size` 大于 0 时按体素降采样，每层最多显示 15 万点。设为 `voxel_size:=0.0` 可全量显示这三层。
窗口默认支持三维环绕。点击 **Top** 切换俯视，点击 **Orbit 3D / Reset** 返回三维视角。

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
| `align.launch.py` 的 `visualize` | `true` | 对齐完成后打开 Iridescence。旧命令的 `rviz:=false` 仍可关闭预览 |
| `update.launch.py` / `ba.launch.py` 的 `rviz` | `true` | 是否启动 RViz |
| `voxel_size` / `scan_stride` | `0.2` m / `1` | Iridescence 的显示体素尺寸和扫描步长，适用于对齐后预览及 `view.launch.py` |
| `point_size` / `alpha` | `1.0` px / `0.45` | 点云初始大小与透明度，运行时可在 Iridescence 中调整 |
| `view.launch.py` 的 `session` / `alignment` / `update` | 均为空 | 单个 Session 目录、对齐结果清单或地图更新结果清单，三选一 |

| 任务 YAML 参数 | 阶段/默认值 | 含义 |
| --- | --- | --- |
| `output_dir` | 三阶段必填 | 新结果目录，相对路径以任务 YAML 所在目录为基准 |
| `method` | align 必填 | `ltslam` 或 `solid`，选择对齐算法 |
| `sessions` | align 必填 | Session 目录列表，第一项为参考 |
| `algorithm_config` | align 可选 | 所选算法的参数 YAML，空值使用包内模板 |
| `alignment` | update 必填 | 上一步生成的 `alignment.yaml` |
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
