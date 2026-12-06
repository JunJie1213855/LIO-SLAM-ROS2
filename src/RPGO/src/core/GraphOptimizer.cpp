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

namespace rpgo {
namespace {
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
}  // namespace

class GraphOptimizer::Impl {
 public:
  explicit Impl(const Settings& s) {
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

    // 采用 kimera pcm 进行优化
    if (s.graph_solver == "kimera_pcm") 
    {
      rpgo::detail::RobustSolverParams params;
      params.setPcm3DParams(s.pcm_odom_threshold, s.pcm_lc_threshold,
                            rpgo::detail::Verbosity::QUIET);
      params.solver = rpgo::detail::Solver::LM;
      // Retain all verified hypotheses for later clique reselection. GNC is off.
      kimera = std::make_unique<rpgo::detail::RobustSolver>(params);
      loop = gaussian;  // PCM uses Gaussian covariance for Mahalanobis checks.
    } 
    // 采用 gtsam 的 isam2 进行优化
    else 
    {
      gtsam::ISAM2Params params;
      params.relinearizeThreshold = 0.01;
      params.relinearizeSkip = 1;
      isam = std::make_unique<gtsam::ISAM2>(params);
      loop = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(s.loop_huber_k), gaussian);
    }
  }
  std::unique_ptr<rpgo::detail::RobustSolver> kimera;
  std::unique_ptr<gtsam::ISAM2> isam;
  gtsam::SharedNoiseModel prior, odometry, loop;
  bool use_pose_marginals = false;
  std::optional<PoseCovariance> previous_covariance;
  std::vector<std::pair<std::size_t, std::size_t>> isam_loops;
};

GraphOptimizer::GraphOptimizer(const Settings& settings)
    : impl_(std::make_unique<Impl>(settings)) {}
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

  // 
  if (m.kimera)
    m.kimera->update(factors, initial, false);  // 里程计更新 Propagate odometry; solve on loop changes.
  else
    m.isam->update(factors, initial);           // 回环更新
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

  // 两种求解器回环添加
  if (m.kimera) {
    m.kimera->update(factors);
  } else {
    gtsam::ISAM2UpdateParams parameters;
    parameters.force_relinearize = true;
    parameters.forceFullSolve = true;
    m.isam->update(factors, gtsam::Values{}, parameters);
    for (int k = 0; k < 3; ++k)
      m.isam->update(gtsam::NonlinearFactorGraph{}, gtsam::Values{}, parameters);
    m.isam_loops.emplace_back(h, i);
  }
}

gtsam::Values GraphOptimizer::estimate() const {
  const auto& m = *impl_;
  // 计算估计值
  return m.kimera ? m.kimera->calculateEstimate() : m.isam->calculateEstimate();
}
// 给 kimera rpgo 优化器计算回环的参数，用于 PCM 检验
std::vector<std::pair<std::size_t, std::size_t>> GraphOptimizer::activeLoops() const {
  const auto& m = *impl_;
  // 如果没有 kimera 优化器，直接返回 isam2 的回环
  if (!m.kimera) return m.isam_loops;
  std::vector<std::pair<std::size_t, std::size_t>> loops;
  // Kimera's selected graph may drop a previously selected hypothesis.
  for (const auto& factor : m.kimera->getFactorsUnsafe()) {
    const auto* edge = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>(factor.get());
    if (!edge) continue;
    const auto h = std::min(edge->key1(), edge->key2());
    const auto i = std::max(edge->key1(), edge->key2());
    if (i > h + 1) loops.emplace_back(h, i);
  }
  std::sort(loops.begin(), loops.end());
  loops.erase(std::unique(loops.begin(), loops.end()), loops.end());
  return loops;
}
}  // namespace rpgo
