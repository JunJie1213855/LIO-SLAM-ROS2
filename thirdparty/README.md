# 工作区第三方依赖

`kiss-matcher-simplify/` 保存 KISS-Matcher 的 C++ 粗配准实现、示例和许可证。源码来自独立仓库 `JunJie1213855/kiss-matcher-simplify` 的提交 `a76cb13`，随工作区版本管理。

RPGO 通过 `RPGO_WITH_KISS_MATCHER` 按需链接其中的 C++ 静态库。常规 `colcon` 在 `src/` 下查找功能包，KISS-Matcher 自带的 ROS 演示入口独立于默认工作区构建。

已有 `fast_gicp` 和 TEASER++ 依赖仍由根目录 `.gitmodules` 管理。RPGO 的构建和运行参数见 [RPGO README](../src/RPGO/README.md)。
