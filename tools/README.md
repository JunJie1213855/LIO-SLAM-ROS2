# 工具说明

本目录保留 slim 分支的离线 RPGO 补检、实时指标曲线和通用地图查看工具。以下命令均在工作区根目录执行。

| 入口 | 功能 |
| --- | --- |
| [rpgo_offline_gui.py](rpgo_offline_gui.py) | 选择 SOLiD Session、框选查询帧、调整参数并运行离线 RPGO 补检 |
| [view_global_map.py](view_global_map.py) | 用 Open3D、Iridescence、Rerun 或 RViz 查看 PCD，可选显示轨迹与关键帧 |
| [online_view_metrics.py](online_view_metrics.py) | 按 [configs/metrics.yaml](configs/metrics.yaml) 查看 Super-LIO 有效观测数与 DALIO 最小特征值 |

内部模块位于 `tools/core/`：`rpgo_offline.py`、`rpgo_gui_core.py`、`rpgo_gui_log.py`、`rpgo_gui_i18n.py` 负责离线补检界面、Session 校验、任务快照、日志解析和翻译；`global_map.py`、`map_viewer_gui.py`、`map_viewer_iridescence.py`、`map_viewer_rerun.py` 负责点云/位姿读取、着色和不同后端的渲染。

## RPGO 离线补检

先构建 RPGO，并确认 `install/rpgo/lib/rpgo/rpgo_session_recheck` 与 `_rpgo_offline*.so` 存在：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/rpgo_offline_gui.py
```

命令行等价入口：

```bash
ros2 run rpgo rpgo_session_recheck --help
```

补检只接受带 `SOLiDs/` 的 Session；新录制的 Session 不再有 `SCs/`/`SCDs/`。原 Session 只读，结果写入新目录；GUI 会在发布前保存配置、选区、日志和临时输出，支持在上一轮结果上继续补检。`--config-root` 需要包含 `backend/nclt.yaml`、`registration/nclt.yaml`、`descriptor/nclt.yaml` 和 `adapter/nclt.yaml`，通常直接使用 `src/RPGO/config`。

## 地图查看

```bash
python3 tools/view_global_map.py /path/to/map.pcd --viewer open3d --label-step 10
python3 tools/view_global_map.py /path/to/map.pcd --viewer iridescence
python3 tools/view_global_map.py /path/to/map.pcd --viewer rerun
```

默认 Open3D 全量读取有限点，不默认降采样。自动读取同目录 `optimized_poses.txt`，支持查看轨迹、关键帧球、帧号、强度/高度着色；若有 `dynamic_points.pcd` 可作为动态层加载。新增 Iridescence/Rerun 查看器需要对应的 Python 包，具体 `--help` 可查看当前环境支持的选项。地图查看器属于可选工具，不影响 RPGO 离线补检。

## Super-LIO 实时指标

```bash
python3 tools/online_view_metrics.py --config tools/configs/metrics.yaml
```

需要图形环境与 `matplotlib`；配置中指定订阅话题、字段、时间窗口和 DALIO 参考线。未开启 DALIO 时 `min_eigenvalue` 为 `NaN`，该曲线自动留空。

测试入口与依赖见 [tests/README.md](../tests/README.md)。
