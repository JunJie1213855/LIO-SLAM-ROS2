#pragma once

#include "rpgo/core/Backend.hpp"
#include <gtsam/nonlinear/Values.h>
#include <memory>

namespace rpgo {
// Internal graph adapter. The backend serializes all calls under graph_mutex_.
class GraphOptimizer {
 public:
  explicit GraphOptimizer(const Settings& settings);
  ~GraphOptimizer();
  void addNode(std::size_t index, const Eigen::Isometry3d& raw,
               const Eigen::Isometry3d& previous_raw,
               const Eigen::Isometry3d& previous_optimized);
  void addLoop(std::size_t historical, std::size_t current,
               const Eigen::Matrix4d& transform);
  gtsam::Values estimate() const;
  std::vector<std::pair<std::size_t, std::size_t>> activeLoops() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rpgo
