# 工作区脚本测试

`tools/` 保存运行工具，`tests/` 保存可重复运行的回归测试。
ROS 包自身的测试继续放在对应包的 `test/` 或 `tests/` 中。
临时测试报告、截图和性能采样写入根目录的 `test_results/`。

从工作区根目录运行：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
python3 -m unittest discover -s tests -v
```

运行单份测试，例如 NCLT：

```bash
python3 -m unittest tests.test_nclt_se3_publisher -v
```

| 测试 | 验证内容 |
| --- | --- |
| `test_session_recheck.py` 的合并图用例 | 独立轨迹恢复、原始边测量/信息保留、无虚假会话拼接边，以及 PCM/iSAM2 两分支 |
| `test_session_align_posegraph.py` | 合并图标准命名、节点与边重编号、原测量保留、真实跨会话测量和旧结果恢复、连续再次合并、分来源时间戳检查 |
| `test_nclt_se3_publisher.py` | 原始包解码、点字段及时间、IMU 坐标轴、发送顺序、前后端标定一致性 |
| `test_rpgo_gui_core.py` | 屏幕矩形投影与深度过滤、多选区集合操作、精确离散查询帧、配置快照、空选区及输入目录保护 |
| `test_session_recheck.py` | 已有描述子读取、全量轨迹/地图导出、源数据不变、拒绝覆盖/写入源目录、拒绝未完成或几何不匹配的 Session；需先编译 RPGO 离线工具 |
| `test_uni_ba_workflow.py` | SessionAlign 导出标准 Session、算法路由、旧任务名称兼容及 Uni-BA 实际求解和预览 |
| `test_ba_session_input.py` | Uni-BA 共用原生 Session 读取器：目录识别、矩阵/帧数/时间戳检查、输出保护、首帧基准恢复和 XYZI 地图；需 C++ 编译器和 PCL 开发库 |
| `test_update_backends.py` | 更新方法选择、递归来源与公共位姿、失败回滚、静态观测强度及 BA 交接、ELitePP 小数据实际运行、HMM-MOS/ERASOR 原生 ROS action 小数据运行、标签混入保护与合并兼容；OpenLMM 用例需构建对应插件并 source 工作区 |
| `test_m_detector_session.py` | M-detector 标准 Session 输入、双向单调时间、传感器坐标变换、输入保护与错误拒绝；需已编译并 source m_detector |
| `test_view_global_map.py` | 点与强度对齐、着色、同目录 Session 位姿识别和显式位姿读取、动态点图层自动/显式选择、格式校验、圆球位置和半径、序号视锥过滤和避让及数量上限 |
| `test_online_view_metrics.py` | 在线指标配置解析、话题/字段映射、区域和曲线开关、覆盖参数、传感器时间轴、回退重置、滑动窗口、NaN 间隔和绘图 |
| `test_freedom_offline.py` | FreeDOM 离线 Session 处理：输入校验、静态/动态点输出、输入保护；需已构建 `freedom` 的 `freedom_offline` |

依赖 NumPy、SciPy、PyYAML、Open3D，以及 ROS 2 Humble 的 `rclpy` 和标准消息。
测试使用临时小数据，不需要真实数据集，不启动 RViz、Open3D 窗口或整段建图。
离线补检测试默认执行 `build/rpgo/rpgo_session_recheck`，可用 `RPGO_SESSION_RECHECK_BIN` 指定其他二进制。
