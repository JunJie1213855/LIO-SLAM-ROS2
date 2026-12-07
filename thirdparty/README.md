# 工作区第三方依赖

| 目录 | 用途 | 构建方式 |
| --- | --- | --- |
| `fast_gicp/` | RPGO 的 GICP / VGICP 精配准 | Git 子模块，由 RPGO 编译所需源码 |
| `teaserpp/` | SuperLIO 参考地图重定位和 RPGO 可选粗配准 | Git 子模块，由 `tools/build_teaserpp.py` 安装到 `install/teaserpp/` |
| `kiss-matcher-simplify/` | RPGO 可选粗配准 | 随主仓库管理，由 `RPGO_WITH_KISS_MATCHER=ON` 启用 |

KISS-Matcher 源码、示例和许可证来自 `JunJie1213855/kiss-matcher-simplify` 的提交 `a76cb13`。

在工作区根目录初始化两个 Git 子模块并构建 TEASER++。

```bash
git submodule update --init -- thirdparty/fast_gicp thirdparty/teaserpp
python3 tools/build_teaserpp.py --jobs 1
```

启用 fast_gicp 的 CUDA 后端时，还需初始化 `nvbio`。

```bash
git -C thirdparty/fast_gicp submodule update --init -- thirdparty/nvbio
```

ROS 2 功能包在 `src/` 下发现，`COLCON_IGNORE` 将上游自带的包和示例排除在工作区构建之外。算法选项和运行方式见 [RPGO README](../src/RPGO/README.md) 与 [SuperLIO README](../src/Location/SuperLIO/README.md)。
