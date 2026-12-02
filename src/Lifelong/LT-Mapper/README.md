# LT-mapper: A Modular Framework for LiDAR-based Lifelong Mapping

本工作区位置为 `src/Lifelong/LT-Mapper`，ROS 包名为 `ltslam`、`removert`。
从 SOLiD session 录制到锚点对齐、Removert 配置与地图输出的中文操作步骤见
[工作区 LT-Mapper 使用指南](../../../docs/3.lifelong_removert.md)。当前实现为离线双会话，尚未接入 SOLiD 检索或共识初始化。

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
## ROS 2 构建与通用运行

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select ltslam removert
source "$WS_DIR/install/setup.bash"
```

两个节点均离线处理。可从各自安装包的 `config/` 复制模板，填入输入会话、输出目录和算法参数。

```bash
LTSLAM_CONFIG="/path/to/ltslam.yaml"
REMOVERT_CONFIG="/path/to/removert.yaml"

ros2 launch ltslam run.launch.py params_file:="$LTSLAM_CONFIG"
# LT-SLAM 完成后，在 Removert YAML 里引用同一坐标系的对齐位姿。
ros2 launch removert run_ltmapper.launch.py params_file:="$REMOVERT_CONFIG" rviz:=true
```

参数格式和数据交接见 [LT-SLAM](ltslam/README.md) 和 [Removert](ltremovert/README.md)。如果要产出统一清单并接 BA，使用 [SessionAlign](../SessionAlign/README.md) 和 [Quickstart](../../../docs/quickstart.md#二unitree-四阶段流程)。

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

## 独立模块与实现

详见[多会话对齐](../../../docs/2.map_merge.md)和[变化检测](../../../docs/3.lifelong_removert.md)。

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
