# Uni-BA

Uni-BA combines pose graph constraints and multi-frame planar LiDAR bundle adjustment. The ROS 2 package and executable are named `uni_ba`. `BABase<Derived>` provides a CRTP entry point. `BALM` implements joint optimization, and `HBA` uses the same solver for overlapping windows and hierarchical submaps.

## Build and run

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select uni_ba --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch uni_ba ba.launch.py session_dir:=/absolute/path/to/session
ros2 launch uni_ba ba.launch.py session_dir:=/absolute/path/to/session \
  config:=$(ros2 pkg prefix uni_ba)/share/uni_ba/config/hba.yaml
colcon test --packages-select uni_ba
```

An existing Session needs `optimized_poses.txt` with row-major 3x4 matrices, six-digit `Scans/000000.pcd` files in each scan's local frame, and optional `times.txt`. Input validation and output export reuse `../common/session_input.hpp`. The input directory is read only. Choose a fresh external `output_dir`, or allow an automatically generated sibling directory. The output contains initial and optimized poses, a symbolic link to the original scans, optional full-resolution XYZI map, resolved run configuration, and a copy of the graph input when supplied. A `.ba_incomplete` marker remains if export fails. Map export streams original scans and preserves intensity.

## Graph input

The BALM YAML enables the first-pose prior and LiDAR factors. The HBA YAML also enables measured odometry to maintain connectivity when planar observations are sparse. When odometry or loops are enabled and `graph_file` is empty, the node automatically loads `session/posegraph.g2o` if it exists. Enable `factors.odometry_enabled` and `factors.loop_enabled` when corresponding measured edges are available, and supply `graph_file` through the launch argument. An enabled edge type with no observations is an error.

Each graph row is whitespace separated, with optional `#` comments.

```text
ODOM from to tx ty tz qx qy qz qw I00 I01 I02 I03 I04 I05 I11 I12 I13 I14 I15 I22 I23 I24 I25 I33 I34 I35 I44 I45 I55
LOOP from to tx ty tz qx qy qz qw I00 I01 I02 I03 I04 I05 I11 I12 I13 I14 I15 I22 I23 I24 I25 I33 I34 I35 I44 I45 I55
```

Frame IDs are zero-based scan indices. The measurement maps points in frame `to` into frame `from`, matching `T_from.inverse() * T_to`. Quaternion order is x,y,z,w and quaternions must be normalized. The 21 entries form the upper triangle of a symmetric positive-definite 6x6 information matrix. Its tangent ordering is rotation x,y,z followed by translation x,y,z. The error is GTSAM Pose3 `Log(Z.inverse() * T_from.inverse() * T_to)` with right-local SE(3) coordinates. Convert covariance and tangent conventions before importing edges. Duplicate edges of the same type for the same unordered frame pair are rejected.

The graph reader also accepts this repository's RPGO Session `posegraph.g2o`, validates its vertices, and permutes information matrices from translation/rotation to GTSAM rotation/translation ordering. This Session exporter saves consecutive frame pairs as odometry and other pairs as loops. An adjacent-frame loop in a generic g2o file cannot be distinguished by this rule and should be supplied through the explicit LOOP format. Sensor-frame Session measurements are imported directly without applying a second extrinsic transform. Other backends' g2o error-coordinate conventions require verification before importing. Optimized trajectory poses alone do not contain the original independent odometry or loop observations.

## Mathematical implementation

The VoxelMap-style map has hashed integer root voxels and adaptive eight-child octrees. Roots use floor division for negative coordinates. A planar leaf stores each observing frame's local point count, mean and centered second moment. This implementation is self-contained and uses the VoxelMap spatial organization. It does not link the frontend's sensor-specific plane covariance code.

Planarity requires sufficient points, at least two frames, lambda0/lambda1 below the configured ratio, and a minimum eigenvalue gap. Failed nodes subdivide until `max_depth`. Each outer iteration rebuilds associations at the current poses. The inner LM iterations keep associations fixed.

For frame i in a leaf, let Ni be its point count, mi its local mean, Li a square root of its local covariance, bi = Ri mi + ti, and mu and n the fitted world centroid and unit normal. The compressed residual contains four entries per observing frame.

```text
sqrt(Ni) * n.transpose() * (bi - mu)
sqrt(Ni) * Li.transpose() * Ri.transpose() * n
```

The squared residual norm equals `N * lambda_min(C)`. `uniform` weighting divides all entries by sqrt(N). `point_count` retains point-count weighting. Whitening uses `factors.lidar_sigma`. The fitted centroid and normal are recomputed during factor evaluation. Analytical Jacobians include eigenvector derivatives and all cross-frame dependencies, using GTSAM's right-local Pose3 tangent. The normal sign is made deterministic. `min_eigen_gap` is in square metres.

GTSAM LM jointly accumulates LiDAR factors, prior factors and odometry/loop BetweenFactors. Loop factors use configurable Huber loss. LiDAR Huber loss is optional and applies to the entire whitened leaf residual block. The solver uses the Gauss-Newton Hessian approximation `J.transpose() * J` with LM damping. The original BALM2 exact second-order eigenvalue Hessian is a possible later extension.

A global first-pose prior is required. Local windows use a tight Gaussian coordinate anchor to permit positive-definite Cholesky elimination, and returned poses are re-expressed to exactly restore the first input pose. Adaptive local solves independently anchor actual disconnected factor components. Graph connectivity is checked before optimization. A window with no retained planes can still optimize through measured pose edges. Disconnected problems report the frame and outer iteration, and HBA reports the failing window range and layer. Connectivity alone does not guarantee geometric observability in a single-plane or other degenerate scene. Use measured odometry where needed.

## HBA implementation and limits

HBA solves overlapping windows in bounded batches of asynchronous jobs. Each original frame is assigned to exactly one merged submap even though windows overlap. Submaps use their window's first optimized pose as anchor. Cross-submap graph measurements and information matrices are transformed into anchor coordinates. Tail frames retain explicit ownership. Recursion stops when the requested level count is reached or the trajectory fits in one window.

By default, HBA propagates the optimized anchor poses back through all hierarchy levels and outputs the resulting original-frame trajectory. It does not construct another all-original-frame BA problem. All enabled factor types participate in the hierarchical solves. Set `hba.final_global_ba: true` to use the hierarchy as initialization for an additional joint BA over all original observations. This optional pass rebuilds original factors, avoiding the addition of intermediate posteriors alongside their original observations. Graph-only execution selects the direct solver even when `algorithm` is `hba`.

Downsampled original scans and upper-level submaps are still retained in memory. Top-level BA size depends on the level count and stride. The optional `hba.final_global_ba` pass includes every original pose and may have a substantially larger memory peak. Keep it disabled for large sessions, and profile the hierarchy itself for the intended dataset. Octree nodes are released after their moments have been copied into factors, before LM linearization and elimination. Robust kernels cannot replace loop validation. Real-dataset accuracy and runtime must be measured before deployment.

## Configuration

`config/balm.yaml` and `config/hba.yaml` enumerate all numerical parameters. `voxelmap.max_depth` controls spatial subdivision, while `hba.levels` controls trajectory hierarchy. The initial root size is 2 m and depth is 2. Input downsampling uses 0.1 m and submap downsampling uses 0.05 m. Both sizes accept zero to disable downsampling. Prior and LiDAR sigmas are standard deviations. Graph input carries information matrices directly.

Package metadata currently uses a placeholder maintainer email, `maintainer@example.com`, pending project ownership details.

## Verification

`core_test.cpp` compares every analytical LiDAR Jacobian column to central differences, checks compressed residual equivalence and both weight modes, extracts octree planes, solves synthetic three-plane scenes, exercises multilevel HBA with tail frames and parallel windows, and checks graph-only and disconnected-graph behavior. `session_test.py` exercises the executable, both YAML profiles, four-factor input, full-resolution map export, and error handling through a temporary Session.

## SessionAlign integration

SessionAlign BA tasks call `uni_ba` in `balm` or `hba` mode and export a standard Session after stable-frame selection. Its optional `graph_file` must use selected-frame numbering. Adaptive mode uses `method: ada_hba`. `algorithm_parameters` can override solver and hierarchy parameters. `preview_poses` publishes atomic KITTI-format snapshots after each BALM outer iteration and the final output for visualization. The old `balm2` and `hba` ROS packages have been removed.

## Ada-HBA

Select `algorithm: ada_hba` or `config/ada_hba.yaml`. This new mode follows the region-partitioning method in the supplied DIVE-Mapping note. It samples each scan, estimates target normals with local PCA, and searches spatial candidate frames within a capped travel-dependent radius. Under the current input alignment, nearest-neighbor distances are fitted by EM with a truncated half-normal/uniform mixture. The scale M-step includes the truncation normalization term and uses bounded one-dimensional minimization. At the default correspondence cutoff, the scale has a 1 cm numerical floor. Global support divides posterior inlier mass by all source sample points, including unsupported points. The divergence is sigma divided by the square root of global support.

Accepted edges accumulate posterior-weighted point-to-plane information. Rotation scaling uses `ada.reference_length`, effective rank is the exponential of normalized eigenvalue entropy, and graph weight is trace/6 times `(effective_rank/6)^ada.rank_beta`. Sampling and spatial candidate counts are bounded by `ada.samples` and `ada.neighbors`. Candidate geometry is directional from lower to higher frame ID. Travel is accumulated in input order, with search radius capped by `ada.max_radius`.

Geometry-connected components are partitioned by scanning twelve edge-weight thresholds and evaluating Normalized Cut in the original weighted graph. Regions above `ada.target_frames` are split when admissible weak boundaries exist. `ada.max_frames` is a hard node budget. If no admissible weak boundary is found above that budget, adjacency-ordered bisection limits the solve size. Singleton regions retain their input geometry. Region members can be nonconsecutive original frames. Region BA reuses BALM. Cross-region measurements are transformed into anchor coordinates before recursion, and the terminal anchor graph is solved without an all-original-frame LiDAR BA.

Enabled original measurements are retained. Partitioning rechecks induced connectivity after every split, including hard-budget bisection. Spatially connected candidate graphs and voxel-plane factor graphs are different. Adaptive local solves anchor each actual factor component and optimize its observable part rather than skipping an entire region. Local regions use dynamically scheduled workers, preserving deterministic region assembly order.

Geometry verification groups all candidate pairs sharing a target frame. Each worker builds that target's search structure once and shares its normal cache across those pairs. At most `min(hba.threads, ada.cache_frames)` targets are active. Results are restored to canonical candidate order before partitioning. This avoids whole-session KD-tree residency and LRU rebuild thrashing.

After hierarchy propagation, `ada.reconcile` enables sparse original-frame fusion. It re-evaluates divergence/information for frame pairs sharing a leaf BA region, projects relative-pose errors onto observable eigen-directions (`ada.observability`), and caps normalized information eigenvalues (`ada.information_cap`). Pre-BA poses are no longer inserted as geometric measurement edges. Original enabled odometry/loop constraints remain in the final graph. Input-trajectory trust regularization uses `ada.translation_prior` metres and `ada.rotation_prior` radians; either zero disables the joint prior. This is regularization toward an already globally aligned input, not a new altitude, gravity or GNSS observation. Its statistical strength requires dataset validation. Geometric relative measurements are influenced by local BA, which also uses odometry, so these derived edges are correlated approximations rather than exact independent marginals.

This implementation requires an already aligned input trajectory. RAP/GICP initial registration remains outside its scope. Height stability from input regularization is not evidence of absolute accuracy by itself.

```bash
ros2 run uni_ba uni_ba --ros-args \
  --params-file src/BA/Uni-BA/config/ada_hba.yaml \
  -p session_dir:=/absolute/path/to/session \
  -p downsample_size:=0.3 -p hba.merged_downsample_size:=0.2
```

SessionAlign BA tasks also accept `method: ada_hba`; its `algorithm_parameters` mapping forwards the `ada.*` options.

## Region exports

HBA and Ada-HBA export regions by default. Set `export_submaps: false` to disable, or change `submap_export_resolution` from its 0.3 m default. Exported clouds use optimization-input geometry, with this additional export downsampling. They use final world coordinates aligned to the input first pose. They show region ownership rather than intermediate local optimization states.

```text
result/hierarchy/
  regions.json             # global region IDs, levels, parents, members, colors, layer colors, bounds
  frame_regions.csv        # level, region ID, original frame ID
  geometry_edges.csv       # Ada-HBA pre-BA divergence, support, rank and edge weight
  level_0/region_0.pcd      # packed RGB, layer hue and per-region brightness
  level_1/region_....pcd
```

At each recorded level every original frame has exactly one owner. Fixed HBA exports the uniquely owned submap geometry, while neighboring optimization windows may overlap. Parent IDs refer to the containing region at the next level. A parent of -1 indicates no next-level containing region. Level zero groups original frames. Geometry-edge node IDs refer to their current hierarchy level. The next level's node order follows the previous level's region order. Each PCD contains final-position points of its original members.

```bash
ros2 run uni_ba view_regions.py /absolute/path/to/result --list
ros2 run uni_ba view_regions.py /absolute/path/to/result --level 0
```

The interactive viewer uses Open3D. `--list` only requires Python's standard library. Higher levels can be selected with `--level 1`, etc. Region export occurs before the Session completion marker is removed, so failed exports remain marked incomplete.

Execution also writes `performance.json` with input, optimization, hierarchy export, full map export and total wall times. `regions.json` includes `level_color_rgb`. The viewer supports `--all-levels --color-by level` for combined layer-color display.

## Profiling

Build with `-DUNI_BA_ENABLE_PROFILING=ON` to retain symbols and frame pointers in the Release binary. Set `profile_csv` to a file in an existing directory to log stage boundaries, monotonic time, wall time, process CPU time, RSS, VmHWM, anonymous RSS, frames and point inventories. The timer is thread-safe and nested. Parallel task durations cannot be summed as wall time. Stage RSS includes persistent data and allocator-retained pages, and is not exclusive allocation attribution.

User-mode perf sampling can be collected with `perf record -e cpu-clock:u -F 49 --call-graph dwarf,4096 -- <command>`, subject to the host's perf permissions. The comparison artifacts retain perf stat counters, raw perf data, stage CSVs and separate external process-memory samples. Downsampling uses count/centroid-only hashed accumulators and preserves sorted deterministic output.
