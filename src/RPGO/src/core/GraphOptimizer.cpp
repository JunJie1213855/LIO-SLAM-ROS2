#include "rpgo/core/GraphOptimizer.hpp"

#include <rpgo/core/RobustSolver.h>
#include <Eigen/Cholesky>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace rpgo {
namespace {
using LoopFactor = gtsam::BetweenFactor<gtsam::Pose3>;

gtsam::SharedNoiseModel diagonal(double rotation, double translation) {
  gtsam::Vector6 sigma;
  sigma << rotation, rotation, rotation, translation, translation, translation;
  return gtsam::noiseModel::Diagonal::Sigmas(sigma);
}

bool validCovariance(const PoseCovariance& p) {
  if (!p.allFinite() || !p.isApprox(p.transpose(), 1e-8)) return false;
  const Eigen::LLT<PoseCovariance> chol(p);
  return chol.info() == Eigen::Success;
}

std::vector<LoopFactor::shared_ptr> loopFactors(const gtsam::NonlinearFactorGraph& graph) {
  std::vector<LoopFactor::shared_ptr> loops;
  for (const auto& factor : graph) {
    const auto edge = std::dynamic_pointer_cast<LoopFactor>(factor);
    if (edge && std::max(edge->key1(), edge->key2()) - std::min(edge->key1(), edge->key2()) > 1)
      loops.push_back(edge);
  }
  return loops;
}
}  // namespace

class GraphOptimizer::Impl {
 public:
  Impl(const Settings& s, UpdateMode mode) : incremental(mode == UpdateMode::Incremental) {
    if (s.graph_solver != "kimera_pcm" && s.graph_solver != "isam2")
      throw std::invalid_argument("graph_solver must be kimera_pcm or isam2");
    if (s.odom_covariance_mode != "fixed" && s.odom_covariance_mode != "pose_marginals")
      throw std::invalid_argument("graph_odom_covariance_mode must be fixed or pose_marginals");
    use_pose_marginals = s.odom_covariance_mode == "pose_marginals";
    if (!std::isfinite(s.pcm_odom_threshold) ||
        !std::isfinite(s.pcm_lc_threshold) || s.pcm_lc_threshold <= 0)
      throw std::invalid_argument("PCM thresholds must be finite; lc threshold must be positive");
    prior = diagonal(s.prior_rotation_sigma, s.prior_translation_sigma);
    odometry = diagonal(s.odom_rotation_sigma, s.odom_translation_sigma);
    const auto gaussian = diagonal(s.loop_rotation_sigma, s.loop_translation_sigma);

    if (s.graph_solver == "kimera_pcm") {
      rpgo::detail::RobustSolverParams params;
      params.setPcm3DParams(s.pcm_odom_threshold, s.pcm_lc_threshold,
                            rpgo::detail::Verbosity::QUIET);
      params.solver = rpgo::detail::Solver::LM;
      kimera = std::make_unique<rpgo::detail::RobustSolver>(params);
      loop = gaussian;  // PCM uses Gaussian covariance for Mahalanobis checks.
    } else {
      loop = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(s.loop_huber_k), gaussian);
    }
    if (incremental || !kimera) {
      gtsam::ISAM2Params params;
      params.relinearizeThreshold = incremental ? 1e-3 : 0.01;
      params.relinearizeSkip = 1;
      // Odometry between loop events extends the last published trajectory.
      // Online loop updates explicitly request threshold-based relinearization.
      params.enableRelinearization = !incremental;
      params.findUnusedFactorSlots = incremental && static_cast<bool>(kimera);
      if (incremental)
        params.optimizationParams = gtsam::ISAM2GaussNewtonParams(1e-4);
      isam = std::make_unique<gtsam::ISAM2>(params);
    }
  }

  gtsam::FactorIndices updateIncrementally(const gtsam::NonlinearFactorGraph& additions,
                                            gtsam::FactorIndices removals = {}) {
    gtsam::ISAM2UpdateParams params;
    params.force_relinearize = true;
    params.removeFactorIndices = std::move(removals);
    auto result = isam->update(additions, {}, params);
    params.removeFactorIndices.clear();
    // Allow large corrections to be relinearized before publishing poses.
    for (int pass = 0; pass < 3; ++pass) {
      if (isam->update({}, {}, params).variablesRelinearized == 0)
        break;
    }
    return std::move(result.newFactorsIndices);
  }

  void synchronizePcmLoops() {
    gtsam::NonlinearFactorGraph additions;
    decltype(pcm_loop_slots) retained;
    // PCM retains factor identity across clique reselection. Track identities as
    // two hypotheses can measure the same pair with different transforms.
    for (const auto& factor : loopFactors(kimera->getFactorsUnsafe())) {
      if (const auto old = pcm_loop_slots.find(factor); old != pcm_loop_slots.end())
        retained.insert(*old);
      else
        additions.push_back(factor);
    }
    gtsam::FactorIndices removals;
    for (const auto& [factor, slot] : pcm_loop_slots) {
      if (!retained.contains(factor))
        removals.push_back(slot);
    }
    if (additions.empty() && removals.empty())
      return;

    const auto slots = updateIncrementally(additions, std::move(removals));
    for (std::size_t i = 0; i < additions.size(); ++i)
      retained.emplace(std::static_pointer_cast<LoopFactor>(additions.at(i)), slots.at(i));
    pcm_loop_slots = std::move(retained);
  }

  const bool incremental;
  std::unique_ptr<rpgo::detail::RobustSolver> kimera;
  std::unique_ptr<gtsam::ISAM2> isam;
  gtsam::SharedNoiseModel prior, odometry, loop;
  bool use_pose_marginals = false;
  std::optional<PoseCovariance> previous_covariance;
  std::vector<std::pair<std::size_t, std::size_t>> isam_loops;
  std::unordered_map<LoopFactor::shared_ptr, gtsam::FactorIndex> pcm_loop_slots;
};

GraphOptimizer::GraphOptimizer(const Settings& settings, UpdateMode mode)
    : impl_(std::make_unique<Impl>(settings, mode)) {}
GraphOptimizer::~GraphOptimizer() = default;

std::optional<PoseCovariance> GraphOptimizer::addNode(
    std::size_t i, const Eigen::Isometry3d& raw,
    const Eigen::Isometry3d& previous_raw,
    const Eigen::Isometry3d& previous_optimized,
    const std::optional<PoseCovariance>& raw_covariance) {
  auto& m = *impl_;
  std::optional<PoseCovariance> current_covariance;
  if (m.use_pose_marginals && raw_covariance && validCovariance(*raw_covariance))
    current_covariance = 0.5 * (*raw_covariance + raw_covariance->transpose());
  std::optional<PoseCovariance> edge_covariance;
  gtsam::NonlinearFactorGraph factors;
  gtsam::Values initial;
  if (!i) { // i = 0 ，说明是第一次添加，那么就作为先验因子
    factors.add(gtsam::PriorFactor<gtsam::Pose3>(0, gtsam::Pose3(raw.matrix()), m.prior));
    initial.insert(0, gtsam::Pose3(raw.matrix()));
  } else {  // i != 0 说明是后面添加的，正常设置节点的序号就行
    const auto delta = gtsam::Pose3(previous_raw.matrix()).between(gtsam::Pose3(raw.matrix())); // 计算里程计差值
    auto noise = m.odometry;
    if (m.previous_covariance && current_covariance) {
      // Right perturbations: delta error = current error - Ad(delta^-1) * previous error.
      // The two endpoint marginals approximate the joint covariance as block diagonal.
      const auto A = delta.inverse().AdjointMap();
      const PoseCovariance propagated = *current_covariance + A * *m.previous_covariance * A.transpose();
      const PoseCovariance symmetric = 0.5 * (propagated + propagated.transpose());
      if (validCovariance(symmetric)) {
        noise = gtsam::noiseModel::Gaussian::Covariance(symmetric, false);
        edge_covariance = symmetric;
      }
    }
    factors.add(gtsam::BetweenFactor<gtsam::Pose3>(i - 1, i, delta, noise));
    initial.insert(i, gtsam::Pose3(previous_optimized.matrix()).compose(delta));                // 设置该边的初始化值
  }

  if (m.kimera)
    m.kimera->update(factors, initial, false);
  if (m.isam)
    m.isam->update(factors, initial);
  m.previous_covariance = std::move(current_covariance);
  return edge_covariance;
}

void GraphOptimizer::addLoop(std::size_t h, std::size_t i,
                             const Eigen::Matrix4d& transform) {
  if (i <= h + 1)
    throw std::invalid_argument("Loop must connect nonconsecutive, increasing graph indices");
  auto& m = *impl_;
  gtsam::NonlinearFactorGraph factors;
  factors.add(gtsam::BetweenFactor<gtsam::Pose3>(h, i, gtsam::Pose3(transform), m.loop));

  if (m.kimera) {
    m.kimera->update(factors, {}, !m.incremental);
    if (m.incremental)
      m.synchronizePcmLoops();
  } else {
    if (m.incremental) {
      m.updateIncrementally(factors);
    } else {
      gtsam::ISAM2UpdateParams params;
      params.force_relinearize = true;
      params.forceFullSolve = true;
      m.isam->update(factors, {}, params);
      for (int pass = 0; pass < 3; ++pass)
        m.isam->update({}, {}, params);
    }
    m.isam_loops.emplace_back(h, i);
  }
}

Eigen::Isometry3d GraphOptimizer::pose(std::size_t index) const {
  const auto& m = *impl_;
  const auto value = m.isam ? m.isam->calculateEstimate<gtsam::Pose3>(index)
                           : m.kimera->calculateEstimate().at<gtsam::Pose3>(index);
  return Eigen::Isometry3d(value.matrix());
}

gtsam::Values GraphOptimizer::estimate() const {
  const auto& m = *impl_;
  return m.isam ? m.isam->calculateEstimate() : m.kimera->calculateEstimate();
}
std::vector<std::pair<std::size_t, std::size_t>> GraphOptimizer::activeLoops() const {
  const auto& m = *impl_;
  if (!m.kimera) return m.isam_loops;
  std::vector<std::pair<std::size_t, std::size_t>> loops;
  auto append = [&](const LoopFactor& edge) {
    loops.emplace_back(std::min(edge.key1(), edge.key2()), std::max(edge.key1(), edge.key2()));
  };
  if (m.incremental) {
    for (const auto& entry : m.pcm_loop_slots)
      append(*entry.first);
  } else {
    for (const auto& edge : loopFactors(m.kimera->getFactorsUnsafe()))
      append(*edge);
  }
  std::sort(loops.begin(), loops.end());
  loops.erase(std::unique(loops.begin(), loops.end()), loops.end());
  return loops;
}
}  // namespace rpgo
