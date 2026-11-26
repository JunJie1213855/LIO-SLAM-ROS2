# 第三方与独立后端

- `RPGO/`：本项目维护的独立回环与位姿图优化包，见 [README](RPGO/README.md)。
- `SC/`：Scan Context 描述子，由 RPGO 编译引用。
- `SOLiD/`：可用于后续地点识别算法扩展，目前未接入。
- `fast_gicp/`：RPGO 使用的 CPU/CUDA 精配准实现；原始供应商源码保持不变。
- `teaserpp/`：固定版本 TEASER++，用于 SuperLIO 参考地图重定位，独立构建安装到工作区 `install/teaserpp`。

RPGO 不使用工作区软链接，构建时通过 `--base-paths src src/SuperLIO_SLAM/third_party/RPGO` 显式发现。该入口避免扫描供应商自带的 ROS 工程，不在 Git 子模块中添加额外文件。TEASER++ 构建仍使用工作区 `tools/build_teaserpp.py`，其固定版本与传递依赖校验保留。
