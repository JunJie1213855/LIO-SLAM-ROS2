# HBA: A Globally Consistent and Efficient Large-Scale LiDAR Mapping Module

## **1. Introduction**
**HBA** is developed to resolve the issue that the divergence within the point cloud map cannot be fully eliminated after pose graph optimization (PGO). Though PGO is time-efficient, it does not directly optimize the mapping consistency. LiDAR bundle adjustment (BA) could mitigate this issue; however, it is too time-consuming on large-scale maps. HBA proposes a hierarchical structure to divide the huge LidAR BA problem into multiple smaller BA problems and use the PGO to smoothly update the entire LiDAR poses. HBA could achieve similar accuracy compared with the original BA method but with much less computation time.

<div align="center">
  <div align="center">
    <img src="figure/lidar_frame.png"  width="100%" />
  </div>
  <font color=#a0a0a0 size=2>Pyramid structure of our proposed Hierarchical Bundle Adjustment.</font>
</div>

## **2. Paper and Video**
Our paper has been publised on [IEEE RA-L](https://ieeexplore.ieee.org/abstract/document/10024300) and the corresponding video could be watched on [Bilibili](https://www.bilibili.com/video/BV1Qg41127j9/?spm_id_from=333.999.0.0) or [YouTuBe](https://youtu.be/CuLnTnXVujw). If you find our work useful in your research, please consider citing:

```
@ARTICLE{10024300,
  author={Liu, Xiyuan and Liu, Zheng and Kong, Fanze and Zhang, Fu},
  journal={IEEE Robotics and Automation Letters}, 
  title={Large-Scale LiDAR Consistent Mapping Using Hierarchical LiDAR Bundle Adjustment}, 
  year={2023},
  volume={8},
  number={3},
  pages={1523-1530},
  doi={10.1109/LRA.2023.3238902}}
```

## **3. Run the Code**
### 3.1 Prerequisites
This package targets **Ubuntu 22.04 / ROS 2 Humble**, C++17, PCL, Eigen3 and GTSAM 4.x.
It uses `ament_cmake` and `rclcpp`.

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-rclcpp ros-humble-pcl-conversions \
  ros-humble-geometry-msgs ros-humble-sensor-msgs \
  ros-humble-visualization-msgs ros-humble-rviz2 \
  libpcl-dev libeigen3-dev ros-humble-gtsam
colcon build --packages-select hba --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

GTSAM must provide a CMake package (`GTSAMConfig.cmake`). If it was installed
from source in a custom prefix, pass `-DGTSAM_DIR=/path/to/lib/cmake/GTSAM`.

If both a source installation in `/usr/local` and `ros-humble-gtsam` are present,
select the Humble installation explicitly:

```bash
colcon build --packages-select hba --cmake-args \
  -DGTSAM_DIR=/opt/ros/humble/lib/cmake/GTSAM
```

The imported `gtsam` target supplies matching headers and libraries. The build
clears the legacy `GTSAM_INCLUDE_DIR` cache to prevent stale include paths when
switching installations. Do not mix headers from GTSAM 4.2 with a 4.3 library.

Run optimization (each invocation updates `pose.json` in place; keep an original copy):

```bash
ros2 launch hba hba.launch.py data_path:=/absolute/path/to/dataset \
  total_layer_num:=3 thread_num:=16 pcd_name_fill_num:=5
```

View the current poses and point clouds:

```bash
ros2 launch hba visualize.launch.py file_path:=/absolute/path/to/dataset \
  pcd_name_fill_num:=5 rviz:=true
```

Evaluate an already merged PCD map:

```bash
ros2 launch hba MME_evaluate.launch.py file_path:=/absolute/path/map.pcd THR_NUM:=8
```

All launch parameters can be overridden on the command line. Paths need no
trailing slash. Dataset paths are required; there are no machine-specific defaults.
The visualization starts automatically and retains the complete map, poses and
markers with reliable, transient-local QoS for RViz instances that connect later.
The `/trajectory_marker` topic now uses `visualization_msgs/msg/MarkerArray`.
The fixed frame is `camera_init`; the ROS 2 RViz configuration is `rviz_cfg/hba.rviz`.

Optional BA debug publishers (`/residual`, `/direct`) can be enabled with
`--cmake-args -DHBA_ENABLE_RVIZ=ON`. Optimization timing uses a monotonic clock
and does not depend on `/clock` or simulated time.

### 3.2 File Structure
To test on your own data, please prepare the file structure as follows: a folder named `pcd` containing point clouds and a `pose.json` file containing the initial poses of each LiDAR scan. Despite its name, `pose.json` is whitespace-separated text, one pose per line, in the format `tx ty tz qw qx qy qz`. PCD scans must be expressed in their local LiDAR frames and indexed from zero. Each hierarchy layer needs at least `WIN_SIZE` poses; reduce `total_layer_num` for small datasets.
```
.
├── pcd
│   ├── 0.pcd
│   └── 1.pcd
└── pose.json
```
### 3.3 Important Parameters
#### in `hba.launch.py` file
* `total_layer_num`: number of layers used in HBA. Default value is `3`.
* `pcd_name_fill_num`: number of prefix zeros in pcd file name (e.g., if pcd starts with `00000.pcd`, please fill in `5`). Default value is `0`.
* `thread_num`: number of threads used in cpu parallel computation. Default value is `16`.
#### in `hba.hpp` file
* `downsample_size`: leaf size used for point cloud downsampling of each LiDAR scan. Default value is `0.1`.
* `voxel_size`: initial voxel size used in LiDAR BA. Default value is `4.0`.
* `eigen_ratio`: threshold used to determine whether this voxel contains valid plane feature. Larger value means less strict threshold. Default value is `0.1`.
* `reject_ratio`: threshold used to reject the largest certain amount of voxels (residuals) used in optimization. Default value is `0.05`.
#### in `ba.hpp` file
* `WIN_SIZE`: window size used in local BA. Default value is `10`.
* `GAP`: stride size between the start of each two adjacent windows. Default value is `5`.
* `layer_limit`: the maximum number of voxel recut times in LiDAR BA. Default value is `2`.

Remark: in the `global_ba` function, we use a slightly larger `eigen_ratio=0.2` parameter than that in local BA, which usually leads to a faster convergence. However, you could adjust them in `cut_voxel` function from the `hba.cpp` file. Smaller voxel size and eigen ratio parameters usually lead to a better accuracy but a longer computation time.

### 3.4 Try Our Data
The zipped pcd files and their initial poses of our self-collected [park](https://drive.google.com/file/d/1vjmTiNULlrZ_7FMSDDy7w2Xw0_B1oz8D/view?usp=sharing) and the public [KITTI 07](https://drive.google.com/file/d/16Cck3c6ie_GT5HXHTy5VlxJc5vPC1O4r/view?usp=sharing) dataset have been uploaded to OneDrive. You could download them and directly run the code with the parameters provided.

Remark: `hba.launch.py` only optimizes the LiDAR poses but does not visualize the point cloud map and `visualize.launch.py` is used to view the point cloud map. One more thing, when you launch the `hba.launch.py`, when the launch completes, it only optimizes the poses once. So if you are not satisfied with the result, you could execute the launch again.

### 3.5 ROS 2 Migration Validation

Validated locally on ROS 2 Humble with PCL 1.12 and GTSAM 4.2:

- All three executables build and install, with BA debug publishing both disabled and enabled.
- All Python launch descriptions load; required-input checks exit with an error instead of hanging.
- A synthetic 60-scan dataset completes two-layer HBA and pose graph optimization, preserving 60 output poses.
- MME evaluation runs through its launch file, including `THR_NUM:=1`.
- A subscriber started after visualization receives the retained map, all 60 poses,
  trajectory markers and pose labels.

These are migration smoke checks; optimization accuracy on real datasets has not
been benchmarked. The visualizer builds a complete map in memory, so its memory
use scales with the total number of downsampled points.

## **4. Applications**

### 4.1 Globally Optimize the Point Cloud Mapping Consistency

#### 4.1.1 Close the Loop in Odometry (See Our Results Below on KITTI Sequences)

<div align="center"><img src="figure/kitti.gif"  width="100%" /></div>
<div align="center"><img src="figure/kitti05.jpg"  width="100%" /></div>

#### 4.1.2 Further Optimize the Mapping Consistency (See Our Results on Self-Collected Dataset)
<div align="center"><img src="figure/lg02.jpg"  width="100%" /></div>

### 4.2 Provide a Point Cloud Map with Centimeter-Level of Precision

<!-- #### 3.2.1 HILTI SLAM Challenge
HBA has participated in [HILTI SLAM Challenge](https://hilti-challenge.com/) and achieved centimeter level of precision (millimeter level in some sequences). Currently, HBA ranked #1 on leaderboard of the [HILTI SLAM Challenge 2022](https://hilti-challenge.com/leader-board-2022.html) and #2 on leaderboard of HILTI SLAM Challenge 2023.

<!-- #### 3.2.2 MARSIM -->
[MARSIM](https://github.com/hku-mars/MARSIM) is a lightweight point-realistic simulator for LiDAR-based UAVs, to which **HBA** has contributed more than ten real-world point cloud maps with centimeter-level of precision.

## **5. Acknowledgements**
In the development of **HBA**, we stand on the state-of-the-art work: [BALM2](https://github.com/hku-mars/BALM).

## **6. License**
The source code is released under [GPLv2](LICENSE) license.

We are still working on improving the performance and reliability of our codes. For any technical issues, please contact us via email xliuaa@connect.hku.hk. For commercial use, please contact Dr. Fu Zhang fuzhang@hku.hk.
