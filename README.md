# LIO-SLAM-ROS2 (slim)

A minimal Ubuntu 22.04 / ROS 2 Humble LiDAR-inertial SLAM workspace. The `slim` branch deliberately keeps only:

| Component | ROS package / location | Responsibility |
| --- | --- | --- |
| KISS-ICP | `kiss_icp`, `src/Location/KISS-ICP` | Optional LiDAR-only odometry baseline |
| Super-LIO | `super_lio_slam`, `src/Location/SuperLIO` | LiDAR-inertial odometry, local map, reference-map relocalization |
| SOLiD descriptor | `solid_ros`, `src/Descriptor/SOLID` | SOLiD descriptor extraction and standalone recording; RPGO shares the core |
| RPGO | `rpgo`, `src/RPGO` | SOLiD loop retrieval, registration, PCM3D + iSAM2 PGO, Session recording/recheck |
| SOLiD map merging | `solid_multi_session` | Multi-session retrieval, GICP verification and joint pose-graph optimization |
| ELitePP | `src/Lifelong/ELitePP` (Python) | Sequential session registration, voxel-ratio dynamic removal and lifelong map accumulation |
| FreeDOM | `freedom`, `src/Lifelong/FreeDOM` | Online/offline free-space dynamic-point removal |
| NavMap / OccMap2D | `navmap_ros` + `mapconversion_msgs`, `src/NavMap` | Pose-aware LIO/RPGO scans to OctoMap, 2D navigation and height maps |

SE(3)-LIO, Scan Context, HBA/BALM2, LAMM/M-detector, SessionAlign and OpenLMM are not part of this branch. ELitePP, FreeDOM and SOLiD multi-session merging are independent tools; there is no unified offline orchestrator.

## Pipeline

```text
LiDAR + IMU -> Super-LIO --+
LiDAR -------> KISS-ICP ---+-> RPGO (SOLiD loops + PGO + Session)
                                     |
                   +-----------------+------------------+
                   v                                    v
          solid_multi_session                    ELitePP / FreeDOM
          SOLiD map alignment                    lifelong update / dynamic removal
```

A standard Session now stores `Scans/`, `SOLiDs/`, timestamps, KITTI poses, `posegraph.g2o`, `optimized_map.pcd` and `session.yaml`. Scan Context files (`SCs/`, `SCDs/`) and the `scan_context` manifest block were removed. RPGO accepts SOLiD only; old Sessions with `SOLiDs/` remain usable, while SC-only Sessions are unsupported.

## Build

Install ROS 2 Humble, GTSAM with unstable, ROBIN/PMC and a built `livox_ros_driver2` environment first. See [thirdparty/README.md](thirdparty/README.md) and [colcon_defaults.yaml](colcon_defaults.yaml).

```bash
source /opt/ros/humble/setup.bash
export LIVOX_INSTALL="/path/to/livox/install"
source "$LIVOX_INSTALL/setup.bash"
cd /home/ros/rosws/LIO-SLAM-ROS2
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash
```

ELitePP is installed separately in its Python environment: `python3 -m pip install -e src/Lifelong/ELitePP`.

For an Airy navigation map, launch `ros2 launch navmap_ros robosense_airy.launch.py mode:=lio` (or `mode:=rpgo`) before bag playback. Configuration and full instructions are in the [NavMap guide](src/NavMap/README.md).

## Entry points

See [README_CN.md](README_CN.md) for the Chinese guide and the package READMEs: [Super-LIO](src/Location/SuperLIO/README.md), [KISS-ICP](src/Location/KISS-ICP/README.md), [SOLiD](src/Descriptor/SOLID/README.md), [RPGO](src/RPGO/README.md), [ELitePP](src/Lifelong/ELitePP/README.md), [FreeDOM](src/Lifelong/FreeDOM/README.md), and [tools](tools/README.md).

Validation:

```bash
ctest --test-dir build/rpgo --output-on-failure
OMP_NUM_THREADS=4 python3 -m unittest discover -s tests -v
```
