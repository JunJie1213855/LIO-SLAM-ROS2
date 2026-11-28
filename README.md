# SuperLIO + RPGO + GLIM

ROS 2 LiDAR / IMU 建图定位、在线回环、参考地图重定位与 GLIM 多会话地图合并。

**运行命令见 [Quickstart](docs/quickstart.md)**：基础建图 → Scan Context 回环 → 保存地图 → 重定位 → 多会话合并。

扫描滤波支持 `fixed`（默认，原固定体素）和 `adaptive`（GenZ-LIO 场景尺度 + PD 控制，观测 / 入图双分辨率）。建图或重定位 launch 可加 `downsample_mode:=adaptive`。

LIO 与重定位仅采用点到面观测，平面匹配失败的点直接丢弃；在 RViz 用蓝色显示参与估计的观测点。

支持通过 CMake 选项 `WITH_JEMALLOC=ON` 为算法节点直接链接 jemalloc，默认关闭。安装、编译和验证方法见 [Quickstart](docs/quickstart.md#可选jemalloc-内存分配器)。

| 功能 | 当前流程 |
|---|---|
| 基础建图定位 | 独立 SuperLIO 前端 LIO，输出连续位姿与点云 |
| 在线回环 | 独立 RPGO：Scan Context → fast_gicp → iSAM2 |
| 保存地图 | 服务保存完整优化关键帧地图，可配置退出自动保存，无需录制 rosbag |
| 重定位 | S 系累积局部地图快照 → TEASER++ / GICP → 状态与协方差变换 → 参考地图跟踪 |
| 地图合并 | 导出各会话关键帧 → GLIM dump → Offline Viewer 配准优化 → merged.pcd |

## 构建

本机使用 Ubuntu 22.04 / ROS 2 Humble。首次构建需安装 PCL、GTSAM、Livox 驱动和 TEASER++；Livox 驱动作为已有 ROS 2 underlay 使用。构建新工作区时在未 source 旧工作区的终端加载基础依赖：

```bash
cd /home/ros/ros_ws/SuperLIO_GLIM_ROS2
source /opt/ros/humble/setup.sh
source /home/ros/ros_ws/livox_ros/install/setup.sh
colcon build --executor sequential
source install/setup.sh
```

后续运行终端只需 `source install/setup.sh`，它会加载构建时记录的 ROS/Livox underlay。无需额外的 SOLiD/HBA 环境脚本或手动修改 `LD_LIBRARY_PATH`。

根目录 `colcon_defaults.yaml` 自动配置包发现、Release、symlink-install 和一致的 GTSAM ABI。本机统一使用 `/usr/local/lib/cmake/GTSAM`；更换依赖安装位置时同步修改该配置。编译生成的 RPATH 保留链接库路径，避免 Humble 与 `/usr/local` 的同名 GTSAM 动态库混用。`colcon list` 可检查当前参与构建的包。

SOLiD 源码现在位于 `src/SOLiD`，仅保留 ROS 2 接口与 C++ 核心。HBA 位于 `src/HBA`，用于合并后几何 BA；BALM2 安装完成后再纳入 Humble 构建验证。GLIM 当前由 `src/glim/COLCON_IGNORE` 排除，不参与默认构建。

TEASER++ 缺失时先执行 `python3 tools/build_teaserpp.py --jobs 1`；只运行建图和回环可在构建命令后加 `--cmake-args -DSUPERLIO_WITH_TEASER=OFF`，但这会覆盖 colcon 默认 cmake 参数，应同时保留统一 GTSAM 和 RPATH 配置。

ROS 2 入口：

```bash
ros2 launch super_lio_slam unitree_slam.launch.py
ros2 launch solid_ros solid.launch.py config:=unitree_l1_no_loop \
  cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom save_dir:=/absolute/new_session
ros2 launch solid_multi_session align.launch.py \
  sessions:="/absolute/firstpart /absolute/secondpart" save_dir:=/absolute/new_alignment
ros2 launch hba hba.launch.py data_path:=/absolute/hba_input pcd_name_fill_num:=6 thread_num:=4
```

这些命令分别启动独立步骤。HBA 需要局部关键帧 PCD 和 `tx ty tz qw qx qy qz` 文本位姿，不能直接读取合并后的完整 PCD 作为 BA 输入。

## 文档与目录

- [Quickstart：完整运行流程](docs/quickstart.md)
- [从旧版回环命令迁移](docs/quickstart.md#旧版命令迁移)
- [SuperLIO 参数、话题与诊断](src/SuperLIO_SLAM/README.md)
- [闭环配准与 iSAM2 PGO 理论](docs/loop_pgo_path.md)
- [重定位坐标系、状态与协方差理论](docs/relocation_math.md)

```text
src/SuperLIO_SLAM/   SuperLIO 前端与参考地图重定位
src/SuperLIO_SLAM/third_party/RPGO/  独立回环库与 ROS 2 包
src/glim/           GLIM 子图优化
src/glim/ros2/      ROS 2 接口与 Offline Viewer
tools/              TEASER++ 构建、关键帧导出与地图格式转换
docs/               使用说明与数学推导
```

### GLIM ROS 2 接口合并

ROS 2 节点、组件和离线查看器已纳入 `glim` 包，源码位于 `src/glim/ros2/`；不再单独构建 `glim_ros`。入口统一为 `ros2 run glim glim_rosnode`、`ros2 run glim glim_rosbag <bag目录>` 和 `ros2 run glim offline_viewer <dump目录>`。节点名、话题、配置键和 `glim::GlimROS` 组件类名保持不变。

从旧工作区升级时，请在新终端仅 source ROS 环境后重新构建；旧的 `install/glim_ros` 是过期产物，不应继续使用。

SuperLIO 保留 `config/common/`（传感器与前端）和 `config/relocation/`（重定位）；回环全部位于 [third_party/RPGO](src/SuperLIO_SLAM/third_party/RPGO/README.md)，支持其他 LIO 的标准话题或 C++ 接口。算法默认 CPU，编译默认自动检测 CUDA、缺失时回退 CPU 构建。
