# LIO-SLAM-ROS2: LiDAR–Inertial Localization and Lifelong Mapping

[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)

English | [简体中文](README_CN.md) | [Full run guide](docs/quickstart.md) | [Package and parameter index](docs/quickstart.md#功能包执行与参数索引)

LIO-SLAM-ROS2 is a **Ubuntu 22.04 / ROS 2 Humble** workspace for LiDAR–inertial odometry, online loop closure, reference-map relocalization, multi-session alignment, lifelong map updates, and offline geometric optimization. Frontends, place descriptors, and offline alignment methods can be selected independently, with standard Sessions connecting the processing stages.

---

## Video demos

Click a cover or link to open the **full video**. All recordings are H.264 MP4 at 720p and 15 fps, with their original duration and playback speed. Audio is retained where present in the source. The six videos total about 157 MB; lightweight covers keep the README quick to load. If the GitHub file page does not offer playback controls, download the MP4 to watch it.

| | |
| --- | --- |
| **SE3LIO adaptive voxelization**<br>[![SE3LIO adaptive voxelization](docs/media/se3lio-adaptive-voxelization.jpg)](docs/media/se3lio-adaptive-voxelization.mp4)<br>[▶ Watch full video · 4:43 · 57.0 MB](docs/media/se3lio-adaptive-voxelization.mp4) | **UrbanNav loop closure**<br>[![UrbanNav loop closure](docs/media/urbannav-loop-closure.jpg)](docs/media/urbannav-loop-closure.mp4)<br>[▶ Watch full video · 6:23 · 27.7 MB](docs/media/urbannav-loop-closure.mp4) |
| **NCLT offline RPGO**<br>[![NCLT offline RPGO](docs/media/nclt-offline-rpgo.jpg)](docs/media/nclt-offline-rpgo.mp4)<br>[▶ Watch full video · 1:45 · 22.8 MB](docs/media/nclt-offline-rpgo.mp4) | **LiLOC map merging**<br>[![LiLOC map merging](docs/media/liloc-mapmerge.jpg)](docs/media/liloc-mapmerge.mp4)<br>[▶ Watch full video · 3:28 · 18.9 MB](docs/media/liloc-mapmerge.mp4) |
| **NCLT relocalization**<br>[![NCLT relocalization](docs/media/nclt-relocalization.jpg)](docs/media/nclt-relocalization.mp4)<br>[▶ Watch full video · 4:07 · 12.7 MB](docs/media/nclt-relocalization.mp4) | **UrbanNav relocalization**<br>[![UrbanNav relocalization](docs/media/urbannav-relocalization.jpg)](docs/media/urbannav-relocalization.mp4)<br>[▶ Watch full video · 1:51 · 17.6 MB](docs/media/urbannav-relocalization.mp4) |

---

## What this project does

A mapping system must track the sensor, close loops, align repeated surveys, and keep its map useful as the environment changes. This workspace organizes those tasks into four stages:

1. **Online mapping and recording**: SuperLIO or SE(3)-LIO fuses LiDAR and IMU measurements; RPGO closes loops, optimizes the pose graph, and records Sessions.
2. **Multi-session alignment**: SOLiD, LT-SLAM, LAMM, or Uni-Mapper brings separate surveys into a shared frame.
3. **Lifelong map updates**: Removert compares observations across sessions to detect changes and select stable scans.
4. **Geometric refinement**: HBA or BALM2 optimizes poses associated with stable observations and reconstructs the map.

![Four stages: online recording, session alignment, map updates, and BA](docs/workflow.svg)

Reference-map relocalization is also available independently: SuperLIO tracks locally, then uses SOLiD retrieval, KISS-Matcher coarse registration, and GICP refinement to enter the reference-map frame.

## Features

- **Frontend choices**: SuperLIO, SE(3)-LIO, and optional LiDAR-only KISS-ICP.
- **Loop closure and graph optimization**: SC / SOLiD retrieval, KISS-Matcher and small_gicp registration, PCM3D or Huber robust handling, and incremental iSAM2 optimization.
- **Reusable recordings**: local keyframe scans, both SC and SOLiD descriptors, timestamps, poses, and g2o graphs for comparing methods on the same data.
- **Multi-session merging**: one `session_align` entry point for four alignment methods and standardized outputs.
- **Map maintenance**: Removert change detection, LAMM dynamic-point cleaning, and offline HBA / BALM2 refinement.
- **Reference-map relocalization**: reference PCD plus a Session in the same frame, with candidate retrieval and registration acceptance checks.
- **Interactive tools**: offline RPGO loop-recheck GUI, NCLT raw-data publisher, and Open3D / Iridescence / Rerun / RViz map viewers.
- **Dataset configurations and examples**: Unitree L1, UrbanNav, NCLT, and Livox Avia; configure topics, per-point timing, and extrinsics for the actual input.

## Environment and dependencies

| Item | Requirements and role |
| --- | --- |
| OS / ROS | Ubuntu 22.04, ROS 2 Humble |
| Build | C++ toolchain, CMake, colcon; Release and symlink-install by default |
| Math and point clouds | Eigen, PCL, OpenCV, yaml-cpp, OpenMP |
| Graph optimization / BA | GTSAM including unstable; Ceres for BALM2 |
| Registration | Bundled KISS-Matcher and small_gicp; KISS-Matcher also requires TBB, ROBIN, FLANN, and LZ4 |
| Logging | glog, gflags |
| Sensor interface | A built and sourced Livox ROS 2 driver environment |
| Offline processing | Python 3, NumPy, PyYAML, SciPy; Open3D for some point-cloud processing and visualization |
| Visualization | RViz; Open3D, Iridescence, or Rerun as needed |

Install ROS 2 and the required native libraries before building. See [shared dependencies](thirdparty/README.md) and [colcon_defaults.yaml](colcon_defaults.yaml). All GTSAM consumers must use matching headers and library ABIs; defaults point to `/usr/local/lib/cmake/GTSAM` and `/usr/local/lib/cmake/GTSAM_UNSTABLE`.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/Location/` | SuperLIO, SE3LIO, and KISS-ICP frontends |
| `src/Descriptor/` | SC and SOLiD descriptors and standalone entry points |
| `src/RPGO/` | Online loops, graph optimization, Session recording, and offline rechecks |
| `src/Lifelong/SessionAlign/` | Unified alignment, map-update, and BA tasks |
| `src/Lifelong/LT-Mapper/` | LT-SLAM alignment and Removert updates |
| `src/Lifelong/LAMM/` | Multi-session merging and dynamic-point cleaning |
| `src/Lifelong/uni-mapper/` | OpenLMM / Uni-Mapper integration |
| `src/BA/` | HBA and BALM2 |
| `thirdparty/` | Shared registration dependencies |
| `tools/` | NCLT publisher, offline RPGO GUI, and map viewers |
| `tests/` | Workspace script and data-handoff regression tests |
| `docs/` | Run guides, implementation notes, and full demo videos |

## Build and checks

Use a fresh terminal without an older workspace overlay. Replace the Livox installation path with your own:

```bash
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2

source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"

MAKEFLAGS=-j2 colcon build --executor sequential
source install/setup.bash
```

The default build skips three optional packages: `solid_ros`, `scancontext_ros2`, and `kiss_icp`. RPGO's internal SC / SOLiD descriptors and `solid_multi_session` are still included. To enable optional packages:

```bash
colcon build --executor sequential \
  --packages-select solid_ros scancontext_ros2 kiss_icp --packages-skip
source install/setup.bash
```

With the dependencies available, run the workspace regression tests. They use small temporary inputs rather than a complete mapping run or visualization windows:

```bash
source /opt/ros/humble/setup.bash
python3 -m unittest discover -s tests -v
```

Some tests require compiled RPGO offline tools, PCL, or Open3D. See [test requirements](tests/README.md).

## Quick start

### 1. Online odometry: Unitree L1 example

Enter the workspace root and source the environment in each terminal. This example runs SE(3)-LIO alone; replace the bag path before replaying it in the second terminal:

```bash
# Terminal 1
source install/setup.bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/unitree_l1.yaml" \
  use_sim_time:=true rviz:=true

# Terminal 2
source install/setup.bash
ros2 bag play /path/to/unitree/session-1 \
  --clock --rate 0.5 --topics /unilidar/cloud /unilidar/imu
```

For loop closure and Session recording, start the frontend, start RPGO separately, then play the bag. Both nodes use `use_sim_time:=true` and follow the bag's `/clock`. See the [Unitree workflow](docs/quickstart.md#二unitree-四阶段流程) for frontend selection, RPGO adapters, and saving commands, or the [UrbanNav example](docs/quickstart.md#三urbannav-在线回环与地图保存) for online loops and map export.

When recording ends, stop RPGO normally and wait for `Saved complete session` before stopping the frontend.

### 2. Align existing Sessions

In a terminal with the workspace sourced, replace the input path with the parent directory of your Sessions:

```bash
SESSIONS_DIR="/absolute/path/to/sessions"
RUN_DIR="$(mktemp -d)"
cat > "$RUN_DIR/align.yaml" <<EOF
method: ltslam
sessions:
  - "$SESSIONS_DIR/session-1"
  - "$SESSIONS_DIR/session-2"
output_dir: "$RUN_DIR/aligned"
EOF
ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

Choose `solid`, `ltslam`, `lamm`, or `uni_mapper` as `method`; the first Session is the reference. Input restrictions and algorithm parameters are documented in [SessionAlign](src/Lifelong/SessionAlign/README.md). Results open in Iridescence by default; append `visualize:=false` to disable it. Subsequent map updates and BA use `update.launch.py` and `ba.launch.py`; task YAML examples are in the [full run guide](docs/quickstart.md).

### 3. Relocalization and offline tools

- **Relocalization**: prepare a reference PCD and a Session in the same frame, then configure SuperLIO using the [relocalization guide](docs/5.relocation.md).
- **Offline loop rechecks**: run `python3 tools/rpgo_offline_gui.py` and select a Session and recheck regions.
- **Map viewing**: run `python3 tools/view_global_map.py /path/to/optimized_map.pcd`; Open3D loads all points and colors by intensity by default, without automatic downsampling.
- **NCLT publishing**: input formats and options are described in the [tools guide](tools/README.md).

## Algorithms and data handoff

SC / SOLiD retrieves candidate places; registration estimates and validates geometric transforms; RPGO inserts accepted constraints into the pose graph. Online loop closure corrects map-side poses and TF while the frontend maintains continuous local tracking. Offline alignment, change detection, and BA share this Session layout:

```text
Session/
├── Scans/                 # Keyframes in the local sensor frame
├── SCs/                   # Scan Context descriptors
├── SOLiDs/                # SOLiD descriptors
├── times.txt
├── posegraph.g2o
├── optimized_poses.txt
├── optimized_map.pcd
└── session.yaml           # Sources, frame ranges, and processing metadata
```

A merged Session can be used in another alignment. Removert updates access the source Sessions recorded in the manifest, so keep their original paths available. The update stage produces `update.yaml` for BA. Legacy `SCDs/` and graph filenames remain compatible inputs; see [Session handoff](src/Lifelong/SessionAlign/README.md#阶段交接).

## Documentation

The detailed guides below are currently in Chinese; both README editions provide the same entry points and commands.

| Topic | Guide |
| --- | --- |
| Build, datasets, and end-to-end workflow | [Quickstart](docs/quickstart.md) |
| Frontends, loops, and recording | [LIO / RPGO](docs/1.lio_loop_rpgo.md) |
| Multi-session alignment | [Map merging](docs/2.map_merge.md) |
| Lifelong updates and change detection | [Removert](docs/3.lifelong_removert.md) |
| Geometric map refinement | [HBA / BALM2](docs/4.lidar_mapba.md) |
| Reference-map relocalization | [Run guide](docs/5.relocation.md) · [Mathematical notes](docs/relocation_math.md) |
| Map and status visualization | [Viewer guide](docs/6.visualization.md) |
| Package entry points and parameters | [Package index](docs/quickstart.md#功能包执行与参数索引) |

## Scope of the demos

The recordings show adaptive voxelization, online loops, offline RPGO, map merging, and reference-map relocalization. They are demonstrations rather than an accuracy or real-time benchmark under controlled conditions. For a new sensor or dataset, check message types, time units, extrinsics, and coordinate frames. Replay nodes must share the bag clock, and only one online loop backend should operate in the same TF tree. Use new output directories for new alignment, update, or BA tasks.

## Licenses and acknowledgments

Integrated upstream components retain their respective licenses; consult the `LICENSE` files in their directories. Provenance of the ported RPGO code is recorded in the [license notes](src/RPGO/licenses/README.md).

Thanks to the open-source work behind SuperLIO, SE(3)-LIO, KISS-ICP, Scan Context, SOLiD, Kimera-RPGO, KISS-Matcher, small_gicp, LT-Mapper / Removert, LAMM, OpenLMM / Uni-Mapper, HBA, BALM, GTSAM, and the visualization tools.
