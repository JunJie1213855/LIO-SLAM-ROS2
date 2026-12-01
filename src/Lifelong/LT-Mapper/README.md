# LT-mapper: A Modular Framework for LiDAR-based Lifelong Mapping

本工作区位置为 `src/Lifelong/LT-Mapper`，ROS 包名为 `ltslam`、`removert`。
从 SOLiD session 录制到锚点对齐、Removert 配置与地图输出的中文操作步骤见
[工作区 LT-Mapper 使用指南](../../../docs/lt_mapper_lifelong.md)。当前实现为离线双会话，尚未接入 SOLiD 检索或共识初始化。

<!-- ------------------------------------------ -->
<!-- ## Overview -->
**LT-mapper** is an open-source, modular framework designed for **LiDAR-based lifelong mapping** in dynamic environments. It enables robots to maintain accurate 3D maps over long time scales, addressing challenges such as:

- Multi-session trajectory alignment (LT-SLAM)
- High/low dynamic object filtering and change detection (LT-removert)
- Efficient map management and change composition (LT-map)
<p align="center"><img src="./doc/challenges.png" width=1000></p>
The framework supports real-world scenarios, handling ephemeral and persistent changes across multiple sessions without requiring perfect initial alignment.

For more deatils, please refer to our [paper](doc/ltmapper.pdf) and [video](https://youtu.be/vlYKfp1p2j8).

<!-- ### Why LT-mapper? -->
<!-- - For LiDAR-based long-term mapping, three challenges exist.  -->
  <!-- <p align="center"><img src="doc/whyltmapper.png" width=1000></p> -->

## Features 
- **Multi-Session SLAM (LT-SLAM):** Align multiple sessions in a shared coordinate system using anchor-node-based pose graph optimization.
- **Dynamic Object Removal (LT-removert):** Efficiently filter high dynamic points and detect low-dynamic changes between sessions.
- **Map Management (LT-map):** Maintain live maps, generate meta-maps, and efficiently compose changes using delta maps.
- **Seamless Modular Integration:** Each module can run seperately via file-based in/out protocol.
<p align="center"><img src="./doc/pipeline.png" width=630></p>

<!-- ------------------------------------------ -->
## ROS 2 Humble build

This checkout targets Ubuntu 22.04 and ROS 2 Humble. Both `ltslam` and
`removert` use `ament_cmake`, `rclcpp`, ROS 2 parameter files and Python launch.
The `ltremovert` directory contains the ROS package named **removert**.
The processing remains offline and supports one central/query session pair.

```bash
source /opt/ros/humble/setup.bash
cd /path/to/SuperLIO_GLIM_ROS2
rosdep install --from-paths src/Lifelong/LT-Mapper --ignore-src -r -y
MAKEFLAGS=-j2 colcon build --packages-select ltslam removert --executor sequential
source install/setup.bash
```

GTSAM 4.x is required by LT-SLAM; the anchor factor uses GTSAM's own shared-pointer
type for cloning. Use the shared GTSAM installation selected by the parent
workspace's `colcon_defaults.yaml`. PCL, OpenCV and OpenMP are also required.
For machines with limited memory, set `CMAKE_BUILD_PARALLEL_LEVEL=2` before building.

Edit the input and output paths in `ltslam/config/params.yaml` and
`ltremovert/config/params_ltmapper.yaml` before running. The paths are examples.
Parameters are node-local under `/**: ros__parameters:`; omit the old
`ltslam/` and `removert/` prefixes when overriding individual parameters.
Keep floating-point parameters and arrays as YAML floating-point values.

```bash
ros2 launch ltslam run.launch.py params_file:=/absolute/path/to/slam.yaml
ros2 launch removert run_ltmapper.launch.py params_file:=/absolute/path/to/removert.yaml rviz:=true
```

`params_file` defaults to the package's installed configuration. `rviz` defaults
to `false`, allowing headless processing. Both nodes finish processing and then
stay alive for visualization until Ctrl-C. Input errors return a nonzero status.
LT-SLAM creates the output directory without deleting existing contents;
output files with matching names are overwritten. Use a new directory per run.

LT-SLAM requires the following files per session (matching zero-based,
contiguous keyframe IDs):

```text
sessions_dir/
  01/
    singlesession_posegraph.g2o
    Scans/       # keyframe .pcd files, numeric filenames
    SCDs/        # matching Scan Context matrices, 20 rows x 60 columns
  02/
    singlesession_posegraph.g2o
    Scans/
    SCDs/
```

LT-removert takes scan directories and aligned pose text files from LT-SLAM.
Each pose line contains a row-major 3x4 transform (12 numbers); 4x4 transforms
are also accepted. Scan filenames must sort in pose order (use zero padding).
Set `isScanFileKITTIFormat: false` for PCD, `true` for KITTI binary scans.
Choose `start_idx`/`end_idx` within the available scans. The principal outputs
are aligned trajectory text files, `updated_map.pcd`, `updated_map_strong.pcd`,
and updated/change keyframe PCDs. This port does not add an online sensor pipeline.

### Synthetic integration check

After building and sourcing the workspace, run:

```bash
python3 src/Lifelong/LT-Mapper/test/smoke_test.py
```

This generates two 12-frame sessions, launches both nodes, checks optimized
trajectory and updated-map outputs, and stops the nodes. Logs and data remain
in the printed temporary directory. This checks the execution path, including
empty change sets; it does not measure real-world map quality. Empty change
clouds are saved as zero-point PCD files instead of aborting the update.

### Docker

From the `docker` directory, run `bash build.sh`, then `bash run.sh`.
The image builds the local checkout; it does not include ROS 1 front ends.
The host's `data` directory is mounted at `/data` for session input/output.
Docker execution requires a Docker installation; its build is separate from the
local colcon build.

<!-- ------------------------------------------ -->
## How to use it

### 0. Single-session Data Generation
To run the LT-mapper, you first need to generate a set of session data containing the following files:

- **Keyframe Point Clouds**  
- **Keyframe Scan Context Descriptors (SCDs)**  
- **Pose Graph File**

You can generate these session data files using the [saver tool](https://github.com/gisbi-kim/SC-LIO-SAM#applications) provided with [SC-LIO-SAM](https://github.com/gisbi-kim/SC-LIO-SAM). Alternatively, the saver is also available in [SC-A-LOAM](https://github.com/gisbi-kim/SC-A-LOAM) and [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM).

### 1. LT-SLAM
**LT-SLAM** module aligns trajectories across multiple sessions. For a step-by-step guide, check out this [tutorial video](https://youtu.be/BXBTVurNToU).

```shell
# modify paths in ltslam/config/params.yaml before you run
ros2 launch ltslam run.launch.py
```

### 2. LT-removert & LT-map
**LT-removert & LT-map** module utilize [Removert](https://github.com/gisbi-kim/removert) to clean single-session data and detect changes between two sessions. 

```shell
# modify paths in ltremovert/config/params_ltmapper.yaml before you run
ros2 launch removert run_ltmapper.launch.py
```

**Outputs**

Once the process is complete, following outputs will be generated:
  <p align="center"><img src="./doc/outputs.png" width=600></p>


<!-- ------------------------------------------ -->
## Example: LT-mapper on ParkingLot dataset

You can download the ParkingLot dataset from this [link](https://bit.ly/ltmapper_parkinglot_data). To replay the data, you may need a [file player](https://github.com/RPM-Robotics-Lab/file_player_mulran).

ParkingLot dataset includes 6 sequences captured over three days at the same spatial site but with varying initial poses.

#### Step 1: Run LT-SLAM
Update paths in ``ltslam/config/params.yaml`` and execute LT-SLAM.

LT-SLAM will automatically align multiple sessions within a shared coordinate system.

<p align="center"><img src="./doc/parkinglot_ltslam.png" width="630"></p>

#### Step 2: Run LT-Removert & LT-Map
Update paths in ``ltremovert/config/params_ltmapper.yaml`` and execute LT-removert & LT-map.

After running LT-Removert & LT-Map, you will get cleaned session data and detected changes between sessions.


<!-- - For the details of use, see [this tutorial video (TBA)](TBA). -->

<!-- ------------------------------------------ -->
## Citation
```bibtex
@inproceedings{kim2022lt,
  title={Lt-mapper: A modular framework for lidar-based lifelong mapping},
  author={Kim, Giseop and Kim, Ayoung},
  booktitle={2022 International Conference on Robotics and Automation (ICRA)},
  pages={7995--8002},
  year={2022},
  organization={IEEE}
}
```

<!-- ------------------------------------------ -->
## Contact 
- Maintained by Giseop Kim and please contact the author via ``gsk@dgist.ac.kr``

### Acknowledgement 
- Big thanks to [Dongjae Lee](https://dongjae0107.github.io/) for contributions in refactoring, dockerization, documentation, and various verifications.

### Contributors 
<a href="https://github.com/gisbi-kim/lt-mapper/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=gisbi-kim/lt-mapper" />
</a>
