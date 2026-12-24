# LIO-SLAM-ROS2: LiDAR–Inertial Localization and Lifelong Mapping

[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)

English | [简体中文](README_CN.md) | [Full run guide](docs/quickstart.md) | [Package and parameter index](docs/quickstart.md#功能包执行与参数索引)

LIO-SLAM-ROS2 is a **Ubuntu 22.04 / ROS 2 Humble** workspace for LiDAR–inertial odometry, online loop closure, reference-map relocalization, multi-session alignment, lifelong map updates, and offline geometric optimization. Frontends, place descriptors, and offline alignment methods can be selected independently, with standard Sessions connecting the processing stages.

---

## Video demos

### SE3LIO adaptive voxelization · 4:43

https://github.com/user-attachments/assets/91fbcbc5-4fd2-4413-8c6c-0e71af5a9443

### UrbanNav loop closure · 6:23

https://github.com/user-attachments/assets/38b2e71c-f5e3-4bcf-946d-02c7d282386f

### NCLT offline RPGO · 1:45

https://github.com/user-attachments/assets/c1d279e6-79c3-4e17-95dc-77076ff15b9d

### LiLOC map merging · 3:28

https://github.com/user-attachments/assets/7e253631-c96e-486e-a165-000c68ca8863

### NCLT relocalization · 4:07

https://github.com/user-attachments/assets/2cce048e-b062-4e96-b5cc-91e304483bb7

### UrbanNav relocalization · 1:51

https://github.com/user-attachments/assets/e204918c-0d59-4d86-831b-975476042a10

---

## What this project does

A mapping system must track the sensor, close loops, align repeated surveys, and keep its map useful as the environment changes. This workspace organizes those tasks into four stages:

1. **Online mapping and recording**: SuperLIO or SE(3)-LIO fuses LiDAR and IMU measurements; RPGO closes loops, optimizes the pose graph, and records Sessions.
2. **Multi-session alignment**: SOLiD, LT-SLAM, LAMM, or Uni-Mapper brings separate surveys into a shared frame.
3. **Lifelong map updates**: Removert compares observations across sessions to detect changes and select stable scans.
4. **Geometric refinement**: HBA or BALM2 optimizes poses associated with stable observations and reconstructs the map.

![Layered architecture: runtime, data inputs, algorithms, Sessions, and applications](docs/workflow_en.svg)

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
| Offline processing | Python 3.10, development headers, pybind11, NumPy, PyYAML, SciPy, Open3D |
| Visualization | RViz; Open3D, Iridescence, or Rerun as needed; fonts-noto-cjk for the offline GUI |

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

Prepare ROS 2 Humble, GTSAM including unstable, ROBIN/PMC, and a separately built `livox_ros_driver2` first. The [build guide](docs/quickstart.md#一环境与构建) lists native dependencies, Python packages, and troubleshooting. All GTSAM consumers must share the same installation.

Install the Python binding build tools and Chinese GUI fonts in Ubuntu, then build from a fresh Bash terminal using the system Python 3.10 environment.

```bash
# Install base dependencies
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-dev pybind11-dev \
  python3-pip fonts-noto-cjk

# Python libraries
python3 -m pip install --user numpy scipy pyyaml open3d
fc-cache -f

# Clone the repository
git clone https://github.com/JunJie1213855/LIO-SLAM-ROS2.git
cd LIO-SLAM-ROS2

# Source the livox_ros_driver2 environment
source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"
```

Once preparation is complete, build the workspace:

```bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash
```

For an existing checkout, enter the repository and rebuild. To update only RPGO and its Python extension, use `MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select rpgo` after sourcing ROS and Livox.

The offline CLI and pybind11 extension are built by default through `RPGO_BUILD_SESSION_RECHECK=ON` and `RPGO_BUILD_OFFLINE_PYTHON=ON`. Build and run with the same Python interpreter. From the workspace root, verify the extension and launch the GUI:

```bash
python3 -c 'from tools.core.rpgo_gui_core import load_offline_binding; print(load_offline_binding().capabilities())'
python3 tools/rpgo_offline_gui.py
```

The GUI holds a persistent C++ Session and reuses its optimizer, descriptors, and scan cache across corrections. It finds `_rpgo_offline*.so` in `install/rpgo/lib/rpgo/` or `build/rpgo/`. It needs a desktop display, such as WSLg. If `Chinese font missing` appears, install `fonts-noto-cjk` in the Ubuntu environment running the GUI and restart it. Renderer-specific dependencies are listed in the [tools guide](tools/README.md).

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

### 1. Download and replay LiLOC data

Download the original ROS 1 School dataset from [LiLOC on Google Drive](https://drive.google.com/drive/folders/14u6axUkISU5j9CxxUYEoU7Le1qneiOvA?usp=sharing). Convert the downloaded `.bag` to ROS 2 format using [rosbags](https://ternaris.gitlab.io/rosbags/topics/convert.html):

```bash
python3 -m pip install --user rosbags

# Convert a ROS 1 bag to ROS 2
rosbags-convert \
  --src /path/to/LiLOC/session-A.bag \
  --dst /path/to/LiLOC/session-A \
  --dst-storage sqlite3 --dst-version 8

# Repeat for session-B and session-C
```

Replace the paths and source filename with your own; `session-A.bag` is an example name. Convert session-B and session-C in the same way, using a new output directory for each bag. If you already have ROS 2 bags, skip conversion.

Enter the workspace root in each terminal. Create the parent directory for recorded Sessions:

```bash
SESSIONS="$PWD/maps/LiLOC/sessions"
mkdir -p "$SESSIONS"
```

Process each Session separately. For session-A, set:

```bash
# Run session-A, session-B, and session-C in turn
SESSION=session-A
```

Choose one of the following frontends for the Mid-360 data.

**SE(3)-LIO**

```bash
# Terminal 1 — LIO frontend
source install/setup.bash
ros2 launch se3_lio run.launch.py \
  config:="$PWD/src/Location/SE3LIO/ros/ros2/config/mid360.yaml" \
  use_sim_time:=true \
  rviz:=false

# Terminal 2 — RPGO
source install/setup.bash
SESSIONS="$PWD/maps/LiLOC/sessions"
SESSION=session-A
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/outdoor.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/se3_lio_liloc.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/liloc.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/outdoor.yaml" \
  enable_loop_closing:=true \
  coarse_registration_method:=kiss_matcher \
  registration_num_threads:=2 \
  graph_solver:=kimera_pcm \
  use_sim_time:=true \
  rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/se3_lio.rviz" \
  session_dir:="$SESSIONS/$SESSION" \
  save_map_path:="$SESSIONS/optimized_map_${SESSION}.pcd" \
  save_map_on_shutdown:=true
```

**SuperLIO**

```bash
# Terminal 1 — LIO frontend
source install/setup.bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/liloc.yaml" \
  use_sim_time:=true \
  rviz:=false

# Terminal 2 — RPGO
source install/setup.bash
SESSIONS="$PWD/maps/LiLOC/sessions"
SESSION=session-A
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/outdoor.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/superlio_liloc.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/liloc.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/outdoor.yaml" \
  enable_loop_closing:=true \
  coarse_registration_method:=kiss_matcher \
  registration_num_threads:=2 \
  graph_solver:=kimera_pcm \
  use_sim_time:=true \
  rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/superlio.rviz" \
  session_dir:="$SESSIONS/$SESSION" \
  save_map_path:="$SESSIONS/optimized_map_${SESSION}.pcd" \
  save_map_on_shutdown:=true
```

Replay the converted bag in another terminal:

```bash
# Terminal 3 — dataset playback
source install/setup.bash
ros2 bag play /path/to/LiLOC/session-A \
  --clock --rate 1.0 --topics /livox/lidar /livox/imu
```

The LiDAR topic must use `livox_ros_driver2/msg/CustomMsg`. If conversion retains the ROS 1 package name `livox_ros_driver`, adapt the message type before replay; renaming the topic alone is insufficient.

For loop closure and Session recording, start RPGO after the frontend and before bag playback; see the [RPGO guide](src/RPGO/README.md). Use the same LiLOC sensor extrinsics for the frontend and RPGO adapter. Both nodes should use `use_sim_time:=true`. Stop RPGO normally and wait for `Saved complete session` before stopping the frontend.

### 2. Align existing Sessions

After recording session-A, session-B, and session-C, set the task directory from the workspace root. Inputs are RPGO Sessions containing `Scans/`, not bag directories.

```bash
RUN_DIR="$PWD/maps/LiLOC"
mkdir -p "$RUN_DIR"
```

**Choose either approach below; you do not need to run both.** The first Session is the reference. Paths are relative to the task YAML, or can be absolute. YAML does not expand shell variables such as `$RUN_DIR`. Output directories must not already exist.

#### Option 1: Pairwise merging with LT-SLAM

LT-SLAM accepts exactly two Sessions per run. Merge A+B first, then merge the resulting AB Session with C. Continue this way for additional Sessions.

Save the following as `$RUN_DIR/align.yaml`:

```yaml
method: ltslam
sessions:
  - sessions/session-A
  - sessions/session-B
output_dir: aligned
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

Once complete, save the following as `$RUN_DIR/align2.yaml`:

```yaml
method: ltslam
sessions:
  - aligned
  - sessions/session-C
output_dir: aligned2
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align2.yaml"
```

#### Option 2: Multi-session merging with SOLiD / LAMM / Uni-Mapper

These methods accept three or more Sessions in a single task. Save the following as `$RUN_DIR/align_multi.yaml` and choose one `method`. Append additional Sessions to the list as needed.

```yaml
method: solid  # Choose solid, lamm, or uni_mapper
sessions:
  - sessions/session-A
  - sessions/session-B
  - sessions/session-C
output_dir: aligned2
```

```bash
ros2 launch session_align align.launch.py config:="$RUN_DIR/align_multi.yaml"
```

SOLiD matches A↔B and A↔C separately, so each query needs sufficient overlap with reference A. If C mainly overlaps B, use the sequential merging workflow in Option 1. Uni-Mapper requires input Sessions to share a parent directory.

Both examples produce `aligned2` for the next step. See [SessionAlign](src/Lifelong/SessionAlign/README.md) for input requirements and parameters, with algorithm examples under `src/Lifelong/SessionAlign/config/urbannav/`. Results open in Iridescence by default; append `visualize:=false` to disable it.

Subsequent map updates and BA use `update.launch.py` and `ba.launch.py`. Option 2 produces multiple queries: add `query: session-C` (or another query name) to the Removert task YAML in the next step. Removert updates only the reference and selected query per run; it does not automatically process all Sessions.

### 3. Dynamic-point removal and map updates

**Choose one of the five approaches below; do not run them in sequence.** All use `session_align update.launch.py`, with the algorithm selected by `method` in the task YAML. Omitting `method` defaults to Removert.

| method | Input | Processing |
| --- | --- | --- |
| `removert` | An aligned, merged Session | Compare the reference with one query, detect changes, and update the map |
| `elitepp` | Original A, B, and C Sessions in order | Register, clean, and integrate each Session; no prior merge from step 2 is needed |
| `m_detector` | One original Session or an aligned, merged Session | Clean each original time sequence in two passes, then accumulate the static map; no cross-session registration |
| `hmm_mos` | One original Session or an aligned, merged Session | OpenLMM HMM-MOS sequential filtering and static-map accumulation |
| `erasor` | One original Session or an aligned, merged Session | OpenLMM ERASOR offline removal and static-map accumulation |

Run the following from the workspace root after completing the build above:

```bash
source install/setup.bash
RUN_DIR="$PWD/maps/LiLOC"
mkdir -p "$RUN_DIR"
```

Save the task YAML files below in `$RUN_DIR`. Paths inside each YAML are relative to that file, or can be absolute. YAML does not expand shell variables such as `$RUN_DIR`. Use an output directory that does not already exist for each run.

#### Option 1: Removert

Save the following as `$RUN_DIR/update_removert.yaml`:

```yaml
method: removert
session: aligned2
output_dir: updated_removert
# query: session-C
algorithm_parameters:
  sequence_vfov: 180.0
  keyframe_gap: 3
  downsample_voxel_size: 0.10
  num_omp_cores: 2
```

If `aligned2` was produced by merging AB+C, AB is the reference and C is the only query, so `query` can be omitted. If A, B, and C were merged in one task, uncomment `query: session-C` (or select B). That run compares A with the selected query; it does not automatically update every source. Set `sequence_vfov` for the actual LiDAR field of view. The remaining settings override the default Removert parameters.

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_removert.yaml"
```

#### Option 2: ELitePP

Install ELitePP in the same Python environment that runs ROS launch. If it is not installed, run this from the workspace root first:

```bash
python3 -m pip install -e src/Lifelong/ELitePP
```

Save the following as `$RUN_DIR/update_elitepp.yaml`. It reads the original A, B, and C Sessions directly; neither `aligned2` nor `query` is needed:

```yaml
method: elitepp
sessions:
  - sessions/session-A
  - sessions/session-B
  - sessions/session-C
output_dir: updated_elitepp
algorithm_parameters:
  seed: 0
  registration: {}
  dor:
    stats: {}
    classify: {}
```

The list defines processing order: A establishes the initial map, then B and C are registered to the accumulated map and integrated in turn. Empty mappings (`{}`) use algorithm defaults. Registration and dynamic-point removal settings belong under `registration` and `dor`, respectively.

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_elitepp.yaml"
```

#### Option 3: M-detector

The workspace build above includes `m_detector`. Save the following as `$RUN_DIR/update_m_detector.yaml`:

```yaml
method: m_detector
session: aligned2
output_dir: updated_m_detector
# params_file: /absolute/path/to/load_config_avia.yaml
# algorithm_config: /absolute/path/to/config_multi_mapping.yaml
algorithm_parameters:
  stable_min_points: 30
```

For the aligned `aligned2` input, the adapter recursively separates the original Sessions, preserves their common-frame poses, cleans each sequence in two passes, and accumulates the results. To clean only A, set `session: sessions/session-A`. M-detector does not align independent A, B, and C Sessions.

`params_file` supplies detector settings; `algorithm_config` supplies the OpenCV configuration. Both default to the package configurations when omitted. The default detector field of view comes from the Avia template and must be adjusted for the actual sensor. Override fields through `algorithm_parameters.dyn_obj`; see the [M-detector task template](src/Lifelong/SessionAlign/config/update_m_detector.yaml). `stable_min_points` only controls the minimum number of static observation points per frame exported for BA; it is not a dynamic-detection threshold.

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_m_detector.yaml"
```

#### Option 4: HMM-MOS (Uni-Mapper)

Use OpenLMM's HMM-MOS filter to process each source in frame order. Build `open_lmm`, `open_lmm_ros`, and `session_align` first. The workspace build enables both HMM-MOS and ERASOR plugins by default.

Save the following as `$RUN_DIR/update_hmm_mos.yaml`:

```yaml
method: hmm_mos
session: aligned2
output_dir: updated_hmm_mos
algorithm_parameters:
  dynamic_remover:
    voxel_size: 0.2
    belief_threshold: 0.99
  map_server:
    save_voxel_size: 0.2
  stable_max_distance_m: 0.35
  stable_min_points: 30
```

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_hmm_mos.yaml"
```

#### Option 5: ERASOR (Uni-Mapper)

Use OpenLMM's offline ERASOR filter. Save the following as `$RUN_DIR/update_erasor.yaml`:

```yaml
method: erasor
session: aligned2
output_dir: updated_erasor
algorithm_parameters:
  dynamic_remover:
    scan_ratio_threshold: 0.20
    min_h: -1.7
    max_h: 3.1
    tf_z: 0.7
    internal_cpu_threads: 1
  map_server:
    save_voxel_size: 0.2
  stable_max_distance_m: 0.35
  stable_min_points: 30
```

```bash
ros2 launch session_align update.launch.py config:="$RUN_DIR/update_erasor.yaml"
```

Neither HMM-MOS nor ERASOR performs cross-session registration. Use an aligned `aligned2` for multiple Sessions, or set `session: sessions/session-A` to clean only A. Merged inputs are recursively separated into their original time sequences, filtered individually with their common-frame poses, and accumulated into a static map. Adjust ERASOR's `min_h`, `max_h`, `tf_z`, and related settings for the sensor mounting height and scene; the example values are starting points.

`dynamic_remover` overrides the selected plugin's defaults. An optional `algorithm_config` may specify a complete OpenLMM configuration directory containing `config.json`, with all referenced files inside that directory. The adapter fixes the input format and single-source execution, disables additional loop factors, and forces `replace_intensity: false` to keep label-display dynamic points out of static outputs. Algorithm voxel sampling still applies; full visualization loads all finite points from the saved result.

For HMM-MOS/ERASOR, the red layer shows original observations farther than `stable_max_distance_m` from the static output. It includes effects of dynamic removal, range filtering, and voxel sampling; **it is not the plugin's per-point dynamic labels**. The same distance selects static observations for BA, defaults to `0.35` metres, and should be adjusted with the voxel size.

All five methods export a standard updated Session, `optimized_map.pcd`, `changes/`, static observations, and a result `update.yaml`. Saved points are previewed in full by default; append `visualize:=false` to disable the preview. ELitePP's removed layer contains points rejected by the last integration. M-detector's removed layer includes dynamic classifications and other points discarded by the detector. These layers do not correspond individually to Removert's HD/LD classes.

For BA, point `update` to the **result manifest inside the selected output directory**: `updated_removert/update.yaml`, `updated_elitepp/update.yaml`, `updated_m_detector/update.yaml`, `updated_hmm_mos/update.yaml`, or `updated_erasor/update.yaml`. Do not use an input task YAML from this section. See [update methods](src/Lifelong/SessionAlign/README.md#选择地图更新方法) for full parameters and the definitions of static observations exported for BA.

### 4. LiDAR map bundle adjustment

HBA and BALM2 refine map poses and point clouds. Create the task configuration:

```bash
RUN_DIR="$PWD/maps/LiLOC"
touch "$RUN_DIR/ba.yaml"
```

Save the following as `$RUN_DIR/ba.yaml`. This example uses the Removert output; change `update` to the chosen method's result manifest:

```yaml
method: balm2
update: updated_removert/update.yaml
output_dir: ba_balm2
min_points: 1000
stride: 1
voxel: 2.0
visualization: live
```

Set `method: hba` to use HBA, with `visualization: after`; live visualization is supported only by BALM2.

Run BA:

```bash
ros2 launch session_align ba.launch.py config:="$RUN_DIR/ba.yaml"
```

### 5. Reference-map relocalization and offline tools

- **Relocalization**: prepare a reference PCD and a Session in the same frame, then configure SuperLIO using the [relocalization guide](docs/5.relocation.md).
- **Offline loop rechecks**: run the command below, select an existing Session and recheck regions, then start the recheck in the GUI.

```bash
python3 tools/rpgo_offline_gui.py
```

- **Map viewing**: run the command below. Open3D loads all points and colors by intensity by default, without automatic downsampling.

```bash
python3 tools/view_global_map.py /path/to/optimized_map.pcd
```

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
