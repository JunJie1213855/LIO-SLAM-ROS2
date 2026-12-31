# 工作区回归测试

`slim` 分支保留与 RPGO、离线 GUI、SUPER-LIO 在线指标、FreeDOM 和地图查看器相关的脚本测试。ROS 包自身的 C++ 测试仍在各自目录，例如 `src/RPGO/test/`。

在工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ctest --test-dir build/rpgo --output-on-failure
OMP_NUM_THREADS=4 python3 -m unittest discover -s tests -v
```

| 测试 | 验证内容 |
| --- | --- |
| `test_session_recheck.py` | SOLiD 缓存 Session 的离线补检、原数据不变、地图导出、图恢复、PCM/iSAM2 与几何不匹配拒绝 |
| `test_rpgo_gui_core.py` | 投影选帧、多选区操作、配置快照、上一轮结果保护与发布后的会话检查 |
| `test_rpgo_gui_log.py` | 回环日志解析、拒绝原因、进度与回环计数 |
| `test_view_global_map.py` | PCD/位姿读取、着色、动态层、序列球和查看器数据准备 |
| `test_online_view_metrics.py` | 在线指标配置解析、时间轴、窗口、NaN 间隔与绘图 |
| `test_freedom_offline.py` | FreeDOM 离线 Session 校验、静态/动态点输出与原数据保护；需构建 `freedom_offline` |

RPGO 原生测试没有构建时会跳过对应的 Python 用例。测试依赖 NumPy、SciPy、PyYAML、Open3D、`rclpy` 与 ROS 2 标准消息；不启动完整建图或可视化窗口。可用 `RPGO_SESSION_RECHECK_BIN` 指定补检二进制路径。

NavMap 的真实 ROS 进程集成测试单独运行（需要先构建 `mapconversion_msgs` 和 `navmap_ros`）：

```bash
ROS_DOMAIN_ID=91 python3 src/NavMap/navmap_ros/test/test_pipeline.py
```

测试覆盖位姿插值、射线原点、RPGO 修正后的历史地图清理、缺帧等待、UGV/UAV 的坡度约束差异和路径升维消息接口。也可运行 `ctest --test-dir build/navmap_ros --output-on-failure`；请使用空闲 ROS domain。
