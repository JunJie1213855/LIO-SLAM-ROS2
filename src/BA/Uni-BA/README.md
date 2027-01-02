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

A global first-pose prior is required. Local HBA windows use a constrained first pose to define their coordinate frame. Graph connectivity is checked before optimization. A window with no retained planes can still optimize through measured pose edges. Disconnected problems report the frame and outer iteration, and HBA reports the failing window range and layer. Connectivity alone does not guarantee geometric observability in a single-plane or other degenerate scene. Use measured odometry where needed.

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

SessionAlign BA tasks call `uni_ba` in `balm` or `hba` mode and export a standard Session after stable-frame selection. Its optional `graph_file` must use selected-frame numbering. `algorithm_parameters` can override solver and hierarchy parameters. `preview_poses` publishes atomic KITTI-format snapshots after each BALM outer iteration and the final output for visualization. The old `balm2` and `hba` ROS packages have been removed.
