#pragma once
#include <Eigen/Geometry>

namespace lamm {

// Anchors/scans are expressed in their own session map frames. Registration
// aligns a source anchor cloud into a target anchor cloud, not into a map.
inline Eigen::Affine3d targetMapFromSourceMap(
    const Eigen::Affine3d& source_anchor,
    const Eigen::Affine3d& target_anchor,
    const Eigen::Affine3d& target_anchor_from_source_anchor) {
  return target_anchor * target_anchor_from_source_anchor * source_anchor.inverse();
}

// A GTSAM BetweenFactor(target_scan, source_scan) needs target_scan_T_source_scan.
inline Eigen::Affine3d scanLoopMeasurement(
    const Eigen::Affine3d& source_anchor,
    const Eigen::Affine3d& target_anchor,
    const Eigen::Affine3d& source_scan,
    const Eigen::Affine3d& target_scan,
    const Eigen::Affine3d& target_anchor_from_source_anchor) {
  return target_scan.inverse() * targetMapFromSourceMap(
      source_anchor, target_anchor, target_anchor_from_source_anchor) * source_scan;
}
}  // namespace lamm
