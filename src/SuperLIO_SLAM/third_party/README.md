# 第三方与独立后端

- `RPGO/`：本项目维护的独立回环与位姿图优化包，见 [README](RPGO/README.md)。
- `Kimera-RPGO/`：暂时保留的上游参考源码，由用户决定是否删除。PCM、求解器与最大团源码已整合进 `RPGO/`，构建和运行不再依赖此目录。
- `SC/`：Scan Context 描述子，由 RPGO 编译引用。
- SOLiD 已迁移到工作区 `src/SOLiD/`，提供独立 ROS 2 session 录制和多会话对齐。
- `fast_gicp/`：RPGO 使用的 CPU/CUDA 精配准实现；原始供应商源码保持不变。
- `teaserpp/`：固定版本 TEASER++，用于 SuperLIO 参考地图重定位，独立构建安装到工作区 `install/teaserpp`。

RPGO 不使用工作区软链接，工作区 `colcon_defaults.yaml` 自动加入嵌套 RPGO 路径，普通 `colcon build --executor sequential` 即可发现。该入口避免扫描供应商自带的 ROS 工程，不在 Git 子模块中添加额外文件。TEASER++ 构建仍使用工作区 `tools/build_teaserpp.py`，其固定版本与传递依赖校验保留。
