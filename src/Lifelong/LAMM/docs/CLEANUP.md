# LAMM / OpenLMM source cleanup

This cleanup removes unsupported leaf applications and unused historical code;
it preserves the working offline ROS 2 processing interfaces.

## LAMM

Retained targets are `btc_loop/rgb_multi_mapping`, `btc_loop/load_cloud_show`
and `m_detector/load_cloud_rgb`. Shared geometry/descriptor code, the result
viewer, RViz presets, TF/markers, dynamic removal, configuration files and
`test/geometry_regression.cpp` remain.

Removed code was absent from the existing compiler dependency closure of the
current targets: the old ROS 1 LIO front end, preprocessing/IMU entry points,
experimental utilities, inactive ikd-Tree/ikd-Forest/FOV implementations and
unused headers. The source-tree ELF executable, editor files, unregistered
historical tests and disposable `tests/ros2_smoke.py` were also removed.
`std_pgo.h`, required IKFoM and clustering headers remain in use.

Previously bundled data were moved, preserving every file's SHA-256, into:

- `$WS/maps/lamm_source_archive/superlio_results/`
- `$WS/maps/lamm_source_archive/kitti_gt/`
- `$WS/maps/lamm_source_archive/m_detector_poses.txt`

The archive contains 608 files
(12.11 MiB). Use the new data path in the
[historical SuperLIO example](SUPERLIO_USAGE.md). Current real-run directories under
`maps/` were not changed. Archived results retain their original diagnostic
status; moving them does not make previously disconnected sessions aligned.

## OpenLMM

Removed `applications/`, `bindings/`, `distribution/`, Docker files, upstream
CI/release/developer scripts and their Makefile. The unsupported STD JSON
configuration and unused `BetweenFactorWithAnchoring` implementation/include
were removed. The enclosing workspace no longer lists deleted packages in
`colcon_defaults.yaml`.

Retained the C++ core, ROS node/actions/services, RViz bridge/control panel,
SC/SOLiD workspace-core plugin adapters, active HMM-MOS/ERASOR removers, disabled
optional remover sources, public contracts, dependency licenses, installed-header
migration manifests and core/ROS regression tests. Runtime state, transaction,
epoch and ABI ownership boundaries are unchanged. See the
[OpenLMM README](../../uni-mapper/README.md) for build and launch commands.

## Scope totals

Removed 312 files totaling
2.50 MiB before documentation
updates. Archived datasets are counted separately. Nested Git histories are
retained; there is no commit or Git-history rewrite in this cleanup.

## Validation results

Validated locally on 2026-12-03:

- `btc_loop`, `m_detector`, `open_lmm` and `open_lmm_ros` configured, built and
  installed successfully with the workspace profile.
- LAMM geometry regression, OpenLMM shared-descriptor and plugin-loader
  contract tests passed. The installed SC/SOLiD plugins also passed the shared
  descriptor test directly.
- All four retained launch descriptions loaded with `--show-args`.
- M-detector message and OpenLMM action interfaces resolved correctly.
- Installed executables and the RViz control panel had no unresolved shared
  library dependencies.
- All 608 archived files matched their pre-move SHA-256 hashes; retained
  Markdown links and Git whitespace checks passed.

The Snap CMake launcher could not start in the agent environment, so the
workspace build used its underlying binary at `/snap/cmake/current/bin/cmake`.
Existing dependency/compiler warnings remain. These checks validate build and
interface integrity; they do not measure real-recording alignment quality.
