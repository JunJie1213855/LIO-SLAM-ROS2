# 第三方依赖

- RPGO 已移至 `src/Location/RPGO/`，见 [README](../../RPGO/README.md)；PCM、求解器与最大团源码由该包维护。
- Scan Context 已移至 `src/Descriptor/SC/`，由 RPGO 编译引用，并提供独立 ROS 2 描述子提取包。
- SOLiD 已迁移到工作区 `src/Descriptor/SOLID/`，提供独立 ROS 2 session 录制和多会话对齐。
- `fast_gicp/`：RPGO 使用的 CPU/CUDA 精配准实现；原始供应商源码保持不变。
- `teaserpp/`：固定版本 TEASER++，用于 SuperLIO 参考地图重定位及 RPGO 可选回环粗配准，独立构建安装到工作区 `install/teaserpp`。

RPGO 与描述子包从工作区 `src/` 自动发现；供应商源码保留在 SuperLIO 包内部，不单独交给 colcon 扫描。TEASER++ 构建仍使用工作区 `tools/build_teaserpp.py`，其固定版本与传递依赖校验保留。
