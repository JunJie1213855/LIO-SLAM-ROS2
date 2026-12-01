# LT-Mapper：双会话对齐、变化检测与地图更新

本指南说明 `src/Lifelong/LT-Mapper` 的独立 ROS 2 入口和参数。使用统一对齐、Removert 和 BA，见 [Quickstart 四阶段流程](quickstart.md#二unitree-四阶段流程)。所有命令从工作区根目录执行。

## 1. 当前功能与 SOLiD 的关系

```text
两个完整 Session（RPGO 或 solid_ros 录制）
  ├→ solid_multi_session：SOLiD / GICP / 共识 / LM
  └→ ltslam：SC / ICP / 锚点图 / iSAM2
                ↓
     共同坐标系轨迹 + 原始扫描
                ↓
   Removert → 更新地图与变化扫描
```

`ltslam` 和 `solid_multi_session` 是使用同一份原始 session 的两种对齐方式。无需先跑 SOLiD 对齐再跑 LT-SLAM，也不应把两套结果的约束重复叠加。统一入口按方法分派并导出共同格式，详见 Quickstart。

| 模块 | 当前输入与职责 | 当前输出 |
| --- | --- | --- |
| LT-SLAM，ROS 包 `ltslam` | 读取一个 central/query 会话对，以 Scan Context 检索、ICP 验证、锚点因子优化轨迹 | 两个会话的局部/公共坐标系轨迹 |
| LT-Removert，ROS 包 `removert` | 读取局部扫描与对齐轨迹，做动态点清理、变化检测及地图组合 | 更新地图、更新扫描和变化扫描 |

LT-SLAM 的全局位姿由“会话锚点 × 会话内关键帧位姿”组成，两者参与优化。默认 `kNumRSLoopsUpperBound: 0` 关闭 RS 补充约束；如需启用，应在已有对齐结果的基础上单独配置、比较。当前实现没有任意 N 会话联合入口。

## 2. 准备输入 session

按 [Quickstart 的 Session 录制步骤](quickstart.md#录制两段-session) 用 RPGO 分别录制 `firstpart`、`secondpart`。已有完整的 SOLiD 录制也可复用。每段结束后先正常停止录制节点，确认保存完成，再停止前端。下文以旧版录制目录 `maps/unitree_solid/` 为例，使用新录制目录时将 `SESSIONS` 指向对应的 `$RUN/sessions`。

预期目录：

```text
maps/unitree_solid/
  firstpart/
    Scans/000000.pcd ...
    SCDs/000000.scd ...
    SOLiDs/000000.txt ...
    singlesession_posegraph.g2o
    times.txt
  secondpart/
    Scans/...
    SCDs/...
    SOLiDs/...
    singlesession_posegraph.g2o
    times.txt
```

LT-SLAM 使用 `Scans/`、`SCDs/` 和 g2o，不使用 `SOLiDs/`。关键帧 ID 为连续的 `0..N-1`，点云、描述子和图节点逐帧对应；SC 矩阵为 20×60。RPGO 与旧版 SOLiD 录制器均生成这些文件。

若主要目标是 Removert 清理，建议使用单扫描 session。现有 Unitree profile 的 `submap.scans: 10` 会累积多次观测；虽然输出仍位于当前关键帧坐标系，但其中各点原始观测位置不同，会影响 Removert 基于传感器视线的判断。可以在录制前复制 profile、将 `submap.scans` 改为 `1`，再把新 YAML 的绝对路径传给 `solid_ros` 的 `config` 参数。此修改只用于新的录制，不能从已有累积子图恢复各次原始扫描。

## 3. 生成本次 LT-SLAM 配置

后续步骤在同一个终端执行，以保留 `$RUN`。如果换终端，重新加载环境并将 `$RUN` 设置为之前打印的绝对路径。

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source install/setup.bash
export SESSIONS="$PWD/maps/unitree_solid"
export RUN="$PWD/maps/ltmapper_$(date +%Y%m%d_%H%M%S)"

python3 - <<'PY'
from pathlib import Path
import os
import yaml
from ament_index_python.packages import get_package_share_directory

sessions = Path(os.environ['SESSIONS']).resolve()
run = Path(os.environ['RUN']).resolve()
central, query = 'firstpart', 'secondpart'
for name in (central, query):
    for relative in ('Scans', 'SCDs', 'singlesession_posegraph.g2o'):
        path = sessions / name / relative
        if not path.exists():
            raise SystemExit(f'缺少 session 输入：{path}')

template = Path(get_package_share_directory('ltslam')) / 'config/params.yaml'
config = yaml.safe_load(template.read_text())
p = config['/**']['ros__parameters']
p.update(sessions_dir=str(sessions), central_sess_name=central,
         query_sess_name=query, save_directory=str(run / 'aligned'),
         numberOfCores=4, kNumRSLoopsUpperBound=0)
run.mkdir(parents=True, exist_ok=False)
(run / 'ltslam.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
print(f'本次输出：{run}')
print(f'配置：{run / "ltslam.yaml"}')
PY
```

此步骤只生成配置，不修改原 session，也不启动优化。输出目录已存在时退出，重新运行请使用新目录。包内默认 `/data/ltmapper/...` 是示例路径，不应直接用于本机数据。

## 4. 运行 LT-SLAM

```bash
ros2 launch ltslam run.launch.py params_file:="$RUN/ltslam.yaml"
```

流程为原图初始化 → SC 跨会话候选与 ICP → 锚点图优化 → 可选 RS 补充约束与再次优化。节点不是实时 LiDAR 接口，不需要播放 bag。

看到 `Processing complete` 后，输出目录主要包含：

```text
$RUN/aligned/
  firstpart_local_aft_intersession_loops.txt
  firstpart_central_aft_intersession_loops.txt
  secondpart_local_aft_intersession_loops.txt
  secondpart_central_aft_intersession_loops.txt
  ..._bfr_intersession_loops.txt
```

- `local`：各自会话局部坐标系。
- `central`：统一参考坐标系，后续 Removert 使用这一组。
- 每行是 KITTI 风格的 3×4 行优先矩阵，共 12 个数，没有时间戳。
- 轨迹行与原 `Scans/` 数字文件名排序一一对应。

处理完成后节点继续存活，正常 Ctrl-C 后再执行下一步。`Processing complete` 只表示流程结束；需要检查跨会话约束是否建立及对齐几何，不能据此认定没有重影或误匹配。LT-SLAM 此阶段不自动输出最终的更新地图 PCD。

### 查看已保存的对齐结果

当前 LT-SLAM 不发布对齐地图话题，附带的 `ltmapper_visualization.rviz` 配置订阅的是 Removert 话题，因此只开启 `rviz:=true` 无法查看这一步的对齐地图。使用工作区离线查看器读取原 session 点云及保存的 `central_aft` 轨迹：

```bash
/usr/bin/python3 tools/view_ltmapper.py --config "$RUN/ltslam.yaml"
```

依赖 Python NumPy、PyYAML、Open3D 和桌面显示环境，不需要重新优化，也不修改输入文件。青色为 central 会话，橙色为 query 会话；黑色背景显示点云与细轨迹线，RGB 坐标轴标记各会话的起点和终点姿态。这些坐标轴表示离线保存的位姿，不是实时机器人 TF。

鼠标左键拖动旋转、滚轮缩放、Ctrl + 左键拖动平移，按 Q 退出。重点检查重叠区域的墙面、柱子和地面是否重合，是否存在明显双层或错位。默认以 0.2 m 体素显示全部扫描；加载较慢时可增加 `--voxel 0.3 --stride 3`，轨迹仍保留所有位姿。

## 5. 生成 Removert 配置

沿用第 3 节的 `$SESSIONS`、`$RUN`，读取 LT-SLAM 的配置和输出生成第二阶段配置：

```bash
python3 - <<'PY'
from pathlib import Path
import os
import yaml
from ament_index_python.packages import get_package_share_directory

run = Path(os.environ['RUN']).resolve()
slam = yaml.safe_load((run / 'ltslam.yaml').read_text())['/**']['ros__parameters']
sessions = Path(slam['sessions_dir'])
central, query = slam['central_sess_name'], slam['query_sess_name']
aligned = Path(slam['save_directory'])
counts = {}
for name in (central, query):
    scans = sorted((sessions / name / 'Scans').glob('*.pcd'))
    pose = aligned / f'{name}_central_aft_intersession_loops.txt'
    lines = [line for line in pose.read_text().splitlines() if line.strip()]
    if not scans or len(lines) != len(scans):
        raise SystemExit(f'{name}: 扫描与位姿数量不一致')
    if any(len(line.split()) != 12 for line in lines):
        raise SystemExit(f'{name}: 需要 KITTI 12 列位姿')
    counts[name] = len(scans)

template = Path(get_package_share_directory('removert')) / 'config/params_ltmapper.yaml'
config = yaml.safe_load(template.read_text())
p = config['/**']['ros__parameters']
p.update(isScanFileKITTIFormat=False,
         central_sess_scan_dir=str(sessions / central / 'Scans'),
         query_sess_scan_dir=str(sessions / query / 'Scans'),
         central_sess_pose_path=str(aligned / f'{central}_central_aft_intersession_loops.txt'),
         query_sess_pose_path=str(aligned / f'{query}_central_aft_intersession_loops.txt'),
         save_pcd_directory=str(run / 'updated') + '/',
         start_idx=0, end_idx=counts[central] - 1, keyframe_gap=1, num_omp_cores=4)
output = run / 'removert.yaml'
with output.open('x') as stream:
    yaml.safe_dump(config, stream, sort_keys=False)
print(f'配置：{output}')
PY
```

该示例使用模板中的默认投影、分辨率与清理参数，它们并非 Unitree L1 的专用标定。实际清理前应按传感器视场、扫描密度与外参检查 `sequence_vfov/hfov`、`remove_resolution_list`、`revert_resolution_list`、`downsample_voxel_size` 等参数。SOLiD session 点云与保存位姿同在传感器系，模板的单位 `ExtrinsicLiDARtoPoseBase` 对应此输入约定。

## 6. 运行 Removert 并查看输出

```bash
ros2 launch removert run_ltmapper.launch.py params_file:="$RUN/removert.yaml"
```

看到 `Processing complete` 后检查：

```text
$RUN/updated/
  updated_map.pcd
  updated_map_strong.pcd
  scans_updated/...
  scans_updated_strong/...
  ...变化扫描目录...
```

地图路径由配置中的 `save_pcd_directory` 决定。完成后同样需要正常 Ctrl-C 结束节点。原 session 是输入，保留原样；每次对齐/更新使用新的 `$RUN`。

若已有 SOLiD 对齐结果，也可以手动将 Removert 的两个 `*_sess_pose_path` 指向对应 `<session>_aligned.txt`。它们同样是 KITTI 12 列、处于共同坐标系；不要使用 `<session>_aligned_tum.txt`。此时跳过 LT-SLAM，直接按第 5 节的参数字段组织 Removert 配置即可。

## 7. 与 BA、PCD 输出的区别

- LT-SLAM / SOLiD 对齐优化的是位姿图；Removert 处理点云清理和地图变化，两者职责不同。
- HBA/BALM2 需要局部关键帧与对应的初始位姿。仅有 `updated_map.pcd` 无法替代这些输入。
- 当前 `tools/solid2ba.py` 直接读取 SOLiD 的 `*_aligned_tum.txt`；它不会自动识别 LT-SLAM 的 `*_central_aft_intersession_loops.txt`。接 LT-SLAM 结果做 BA 需要结合原 `times.txt` 转换格式，新流程的 `session_map.py ba` 可通过统一清单接入两种对齐结果。
- SOLiD → BA 的可用命令见 [Quickstart 旧版 BA 示例](quickstart.md#已有-solid-结果直接运行-ba)。

## 8. 复查安装与执行路径

在已加载工作区环境的终端执行：

```bash
ros2 launch ltslam run.launch.py --show-args
ros2 launch removert run_ltmapper.launch.py --show-args
python3 src/Lifelong/LT-Mapper/test/smoke_test.py
```

前两条只列参数；最后一条会生成临时合成 session，运行两个离线节点并检查轨迹和地图输出，不读取真实记录会话。它验证接口和执行路径，不衡量真实数据的对齐或动态清理质量。

源码与上游说明见 [LT-Mapper README](../src/Lifelong/LT-Mapper/README.md)。
