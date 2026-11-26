# 拆分验证记录（2026-11-26）

环境：WSL Ubuntu 22.04、ROS 2 Humble、GCC、CUDA 12.1、RTX 4060 Ti。源码所在工作区 `/home/ros/rosws/SuperLIO_GLIM_ROS2`。验证使用独立的 `build/refactor_ros` 和 `install/refactor_ros`。验证完成后已按要求移除 `src/rpgo` 软链接；这些历史构建产物引用旧源码路径，重新构建应使用 README 中显式指定包路径的命令及新的构建目录。

## 已通过

- 独立纯 C++ CPU 构建：`RPGO_WITH_CUDA=AUTO`，通过 `CMAKE_DISABLE_FIND_PACKAGE_CUDAToolkit=TRUE` 模拟无 CUDA toolkit；正常生成 CPU 版本。测试通过，`ldd` 确认不链接 CUDA runtime。
- 独立安装后，由 `examples` 使用 `find_package(rpgo)` 构建和运行；不需要 ROS/SuperLIO，能接收外部位姿与机体系 PCD 并导出地图。
- 实际 CPU 算法：FastGICP、FastGICPSingleThread、FastVGICP；实际 GPU 算法：FastVGICPCuda、NDTCuda，均通过已知刚体变换检查。
- 最终 ROS 构建：独立 `rpgo` 和 `super_lio_slam` 两包完成。
- RPGO CTest：3/3（异步回环与图优化、完整地图导出、子图与配准验收边界）。
- SuperLIO CTest：7/7（自适应采样、LIO 采样、点到面观测、参考地图粗/精配准、重定位状态、运动重定位及自适应模式）。
- ROS 回归：12 项通过，涵盖在线回环、非零姿态/位移、配准拒绝、时间门限、三种点云坐标输入、GPU 标准话题输入、异步队列淘汰与迟到结果、传感器时间及仿真时间、保存服务与退出自动保存。
- 真实 `relocation_node` 合成运动测试：经历 IMU 初始化、局部跟踪、异步配准和参考地图跟踪。
- 启动参数：RPGO 独立入口、SuperLIO/RPGO 组合入口、SuperLIO 传感器入口均通过 `--show-args`。
- 设备错误检查：不支持的算法/设备组合、隐藏 GPU 后显式请求 CUDA，均返回清楚的失败原因。
- 新 `rpgo/msg/KeyFrame`（含超过 uint32 范围的 ID）实际写入 rosbag，成功导出 3 帧优化位姿、世界系点云，共 60 点。
- Python 入口语法与 `git diff --check` 通过；SuperLIO 源文件/头文件不再包含回环节点、Scan Context、iSAM2 或专用关键帧发布。

## 重现

```bash
source /opt/ros/humble/setup.bash
source install/refactor_ros/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:$PWD/install/teaserpp/lib:${LD_LIBRARY_PATH:-}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file://$PWD/src/SuperLIO_SLAM/config/common/cyclonedds_wsl.xml
ctest --test-dir build/refactor_ros/rpgo --output-on-failure
ctest --test-dir build/refactor_ros/super_lio_slam --output-on-failure
python3 src/SuperLIO_SLAM/third_party/RPGO/ros2/test/generic_lio_smoke.py \
  --backend install/refactor_ros/rpgo/lib/rpgo/rpgo_backend_node --coordinates odom
```

本机 ROS 通信验证使用已有的 Cyclone DDS WSL 配置。默认 Fast DDS 在本次隔离进程测试中未能完成发现，因此不将其记为已验证。构建仍有原工作区 `/usr/local/lib` 与系统 TBB 的搜索路径警告，运行时使用已选定的库路径完成上述检查。

详细日志与机器可读结果保存在工作区 `test_results/rpgo_refactor/verification_summary.json` 及同目录日志。未进行完整实测 bag 的精度或实时性能评估。
