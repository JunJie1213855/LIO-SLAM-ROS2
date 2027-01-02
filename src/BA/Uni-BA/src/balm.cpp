#include "balm.h"

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <Eigen/Cholesky>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <set>
#include <sstream>

namespace uni_ba {
namespace {
// 构造叉乘矩阵，使 skew(p) * q 等于 p.cross(q)。
Eigen::Matrix3d skew(const Eigen::Vector3d& p) {
  Eigen::Matrix3d result;
  result << 0., -p.z(), p.y(), p.z(), 0., -p.x(), -p.y(), p.x(), 0.;
  return result;
}
// 保持因子键与点簇统计量的排列一致，雅可比也采用相同顺序。
gtsam::KeyVector keysFor(const std::vector<FrameMoments>& moments) {
  gtsam::KeyVector keys;
  for (const auto& moment : moments) keys.push_back(moment.frame);
  return keys;
}
// 先按长度噪声白化整个平面残差块，再按需应用块级 Huber 核。
gtsam::SharedNoiseModel lidarNoise(size_t count, const Config& config) {
  gtsam::SharedNoiseModel noise =
      gtsam::noiseModel::Isotropic::Sigma(4 * count, config.lidar_sigma);
  if (config.lidar_huber > 0.)
    noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(config.lidar_huber),
        noise);
  return noise;
}
}  // namespace

LidarBAFactor::LidarBAFactor(std::vector<FrameMoments> moments,
                             const Config& config)
    : NoiseModelFactor(lidarNoise(moments.size(), config), keysFor(moments)),
      moments_(std::move(moments)),
      scale_(1.) {
  size_t count = 0;
  for (const auto& moment : moments_) count += moment.count;
  // 压缩残差默认表示 N * lambda_min，除以 sqrt(N) 后得到等体素权重。
  if (config.weight_mode == "uniform") scale_ = 1. / std::sqrt(double(count));
}

gtsam::Vector LidarBAFactor::unwhitenedError(
    const gtsam::Values& values, gtsam::OptionalMatrixVecType jacobians) const {
  const size_t size = moments_.size();
  std::vector<Eigen::Matrix3d> rotations(size), covariances(size);
  std::vector<Eigen::Vector3d> centers(size);
  double count = 0.;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  // 将每帧局部质心和协方差变换到世界系，按点数计算总质心。
  for (size_t i = 0; i < size; ++i) {
    const auto& pose = values.at<gtsam::Pose3>(keys()[i]);
    rotations[i] = pose.rotation().matrix();
    centers[i] = pose.transformFrom(moments_[i].mean);
    covariances[i] = rotations[i] * moments_[i].root *
                     moments_[i].root.transpose() * rotations[i].transpose();
    count += moments_[i].count;
    mean += double(moments_[i].count) * centers[i];
  }
  mean /= count;
  // 总协方差包含帧内离散程度，以及各帧质心相对总质心的偏移。
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < size; ++i) {
    const Eigen::Vector3d delta = centers[i] - mean;
    covariance += double(moments_[i].count) *
                  (covariances[i] + delta * delta.transpose()) / count;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(covariance);
  if (es.info() != Eigen::Success || !es.eigenvalues().allFinite())
    throw std::runtime_error("Invalid plane covariance");
  Eigen::Vector3d normal = es.eigenvectors().col(0);
  // 特征向量的符号不唯一，统一最大绝对值分量为正以稳定残差方向。
  Eigen::Index sign_axis;
  normal.cwiseAbs().maxCoeff(&sign_axis);
  if (normal[sign_axis] < 0.) normal = -normal;
  // 每帧的一维质心残差与三维协方差残差共同保留全部点到平面误差。
  gtsam::Vector residual(4 * size);
  for (size_t i = 0; i < size; ++i) {
    const double scale = scale_ * std::sqrt(double(moments_[i].count));
    residual[4 * i] = scale * normal.dot(centers[i] - mean);
    residual.segment<3>(4 * i + 1) = scale * moments_[i].root.transpose() *
                                     rotations[i].transpose() * normal;
  }
  if (!jacobians) return residual;
  jacobians->assign(size, gtsam::Matrix::Zero(4 * size, 6));
  // GTSAM Pose3 使用右扰动，增量顺序为旋转 xyz、平移 xyz。
  // 对第 j 帧求导时，拟合平面随之变化，因此其他帧残差也有非零导数。
  for (size_t j = 0; j < size; ++j) {
    const double fraction = double(moments_[j].count) / count;
    for (int axis = 0; axis < 6; ++axis) {
      const Eigen::Vector3d basis = Eigen::Vector3d::Unit(axis % 3);
      Eigen::Vector3d dc;
      Eigen::Matrix3d ds = Eigen::Matrix3d::Zero();
      if (axis < 3) {
        dc = -rotations[j] * skew(moments_[j].mean) * basis;
        const Eigen::Matrix3d local_cov =
            moments_[j].root * moments_[j].root.transpose();
        ds = rotations[j] *
             (skew(basis) * local_cov - local_cov * skew(basis)) *
             rotations[j].transpose();
      } else {
        dc = rotations[j] * basis;
      }
      const Eigen::Vector3d delta = centers[j] - mean;
      // fraction 同时给出该帧对总质心和总协方差变化的点数权重。
      const Eigen::Matrix3d d_cov =
          fraction * (ds + dc * delta.transpose() + delta * dc.transpose());
      Eigen::Vector3d dn = Eigen::Vector3d::Zero();
      // 单特征向量导数沿其余两个特征方向展开，分母为特征值间隔。
      for (int eigen = 1; eigen < 3; ++eigen) {
        const double gap = es.eigenvalues()[0] - es.eigenvalues()[eigen];
        if (std::abs(gap) < 1e-12)
          throw std::runtime_error("Degenerate plane eigenvalue gap");
        const Eigen::Vector3d direction = es.eigenvectors().col(eigen);
        dn += direction * (direction.dot(d_cov * normal) / gap);
      }
      for (size_t i = 0; i < size; ++i) {
        const double scale = scale_ * std::sqrt(double(moments_[i].count));
        Eigen::Vector3d dcenter = -fraction * dc;
        if (i == j) dcenter += dc;
        (*jacobians)[j](4 * i, axis) =
            scale * (dn.dot(centers[i] - mean) + normal.dot(dcenter));
        Eigen::Vector3d dlocal_normal = rotations[i].transpose() * dn;
        // 自身旋转还会改变世界法向量在该帧局部坐标系下的表示。
        if (i == j && axis < 3)
          dlocal_normal -= skew(basis) * rotations[i].transpose() * normal;
        (*jacobians)[j].block<3, 1>(4 * i + 1, axis) =
            scale * moments_[i].root.transpose() * dlocal_normal;
      }
    }
  }
  return residual;
}

void validate(const Config& c) {
  const std::vector<double> positive{
      c.map.voxel_size,    c.map.eigen_ratio,      c.map.min_eigen_gap,
      c.lidar_sigma,       c.prior_rotation_sigma, c.prior_translation_sigma,
      c.relative_tolerance};
  for (double value : positive)
    if (!std::isfinite(value) || value <= 0.)
      throw std::runtime_error("Expected finite positive configuration value");
  for (double value :
       {c.downsample, c.merged_downsample, c.loop_huber, c.lidar_huber})
    if (!std::isfinite(value) || value < 0.)
      throw std::runtime_error(
          "Expected finite nonnegative configuration value");
  if (c.map.eigen_ratio >= 1. || c.map.max_depth < 0 || c.map.max_depth > 12 ||
      c.map.min_points < 3 || c.map.min_frames < 2 || c.outer_iterations < 1 ||
      c.lm_iterations < 1 || c.levels < 1 || c.window_size < 2 ||
      c.stride < 1 || c.stride >= c.window_size || c.threads < 1)
    throw std::runtime_error("Invalid map, solver or hierarchy configuration");
  for (double value : {c.ada_radius, c.ada_max_radius, c.ada_distance,
                       c.ada_divergence, c.ada_support, c.ada_length})
    if (!std::isfinite(value) || value <= 0.)
      throw std::runtime_error("Ada-HBA requires positive finite metrics");
  if (!std::isfinite(c.ada_beta) || c.ada_beta < 0. ||
      !std::isfinite(c.ada_drift) || c.ada_drift < 0. ||
      c.ada_max_radius < c.ada_radius || c.ada_support > 1. ||
      c.ada_samples < 10 || c.ada_neighbors < 1 || c.ada_target < 2 ||
      c.ada_max_frames < c.ada_target || c.ada_min_frames < 1)
    throw std::runtime_error("Invalid Ada-HBA partition configuration");
  if (c.ada_cache_frames < 1 || !std::isfinite(c.ada_information_cap) ||
      c.ada_information_cap <= 0. || !std::isfinite(c.ada_observability) ||
      c.ada_observability <= 0. || c.ada_observability >= 1. ||
      !std::isfinite(c.ada_translation_prior) || c.ada_translation_prior < 0. ||
      !std::isfinite(c.ada_rotation_prior) || c.ada_rotation_prior < 0.)
    throw std::runtime_error(
        "Invalid Ada-HBA reconciliation/cache configuration");
  if (c.weight_mode != "point_count" && c.weight_mode != "uniform")
    throw std::runtime_error("weight_mode must be point_count or uniform");
}

void writePreview(const std::string& path, const Poses& poses) {
  if (path.empty()) return;
  const auto temporary = path + ".tmp";
  std::ofstream file;
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file.open(temporary);
  file << std::setprecision(17);
  for (const auto& pose : poses) {
    const auto matrix = pose.matrix();
    for (int row = 0; row < 3; ++row)
      for (int column = 0; column < 4; ++column)
        file << matrix(row, column) << (row == 2 && column == 3 ? '\n' : ' ');
  }
  file.close();
  // 显示进程每次只会读到完整快照，局部 HBA 窗口不写入原始帧预览。
  std::filesystem::rename(temporary, path);
}

Cloud downsample(const Cloud& cloud, double resolution) {
  if (resolution == 0.) return cloud;
  struct Centroid {
    size_t count = 0;                                // 已累计点数。
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();  // Welford 在线质心。
  };
  std::unordered_map<VoxelKey, Centroid, VoxelHash> voxels;
  voxels.reserve(std::min<size_t>(cloud.size(), 1 << 20));
  for (const auto& point : cloud) {
    VoxelKey key;
    for (int axis = 0; axis < 3; ++axis) {
      const double index = std::floor(point[axis] / resolution);
      if (!std::isfinite(index) || std::abs(index) > 9e15)
        throw std::runtime_error("Invalid downsample coordinate");
      key.index[axis] = static_cast<int64_t>(index);
    }
    auto& centroid = voxels[key];
    ++centroid.count;
    centroid.mean += (point - centroid.mean) / double(centroid.count);
  }
  std::vector<std::pair<VoxelKey, Eigen::Vector3d>> ordered;
  ordered.reserve(voxels.size());
  for (const auto& entry : voxels)
    ordered.emplace_back(entry.first, entry.second.mean);
  std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
    return a.first.index < b.first.index;
  });
  Cloud result;
  result.reserve(ordered.size());
  for (const auto& entry : ordered) result.push_back(entry.second);
  return result;
}

std::vector<Edge> readGraph(const std::string& path, size_t pose_count) {
  if (path.empty()) return {};
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read graph file: " + path);
  std::vector<Edge> edges;
  std::set<std::tuple<bool, size_t, size_t>> seen;
  std::string line;
  size_t line_number = 0;
  std::vector<bool> vertices(pose_count, false);
  bool has_g2o_vertices = false;
  while (std::getline(file, line)) {
    ++line_number;
    line = line.substr(0, line.find('#'));
    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
    std::istringstream row(line);
    std::string type;
    row >> type;
    if (type == "VERTEX_SE3:QUAT") {
      // Session 的顶点仅用于校验编号，优化初值仍来自 optimized_poses.txt。
      size_t id;
      Eigen::Vector3d translation;
      double qx, qy, qz, qw;
      std::string extra;
      if (!(row >> id >> translation.x() >> translation.y() >>
            translation.z() >> qx >> qy >> qz >> qw) ||
          id >= pose_count || vertices[id] || row >> extra)
        throw std::runtime_error("Invalid or duplicate g2o vertex at line " +
                                 std::to_string(line_number));
      const Eigen::Quaterniond quaternion(qw, qx, qy, qz);
      if (!translation.allFinite() || !quaternion.coeffs().allFinite() ||
          std::abs(quaternion.norm() - 1.) > 1e-4)
        throw std::runtime_error("Invalid g2o vertex pose");
      vertices[id] = true;
      has_g2o_vertices = true;
      continue;
    }
    const bool g2o_edge = type == "EDGE_SE3:QUAT";
    Edge edge;
    Eigen::Vector3d t;
    double qx, qy, qz, qw;
    if (!(row >> edge.from >> edge.to >> t.x() >> t.y() >> t.z() >> qx >> qy >>
          qz >> qw))
      throw std::runtime_error("Invalid graph row " +
                               std::to_string(line_number));
    // RPGO Session 导出连续编号的里程计链，其余边为回环。
    // 通用 g2o 不携带因子类型，邻接回环需使用显式 LOOP 格式表达。
    edge.loop =
        g2o_edge
            ? std::max(edge.from, edge.to) - std::min(edge.from, edge.to) != 1
            : type == "LOOP";
    if ((type != "ODOM" && type != "LOOP" && !g2o_edge) ||
        edge.from >= pose_count || edge.to >= pose_count ||
        edge.from == edge.to)
      throw std::runtime_error("Invalid graph type or frame indices");
    Eigen::Quaterniond q(qw, qx, qy, qz);
    if (!t.allFinite() || !q.coeffs().allFinite() ||
        std::abs(q.norm() - 1.) > 1e-4)
      throw std::runtime_error(
          "Graph requires finite translation and unit quaternion");
    edge.measurement = gtsam::Pose3(gtsam::Rot3(q.normalized()), t);
    edge.information.setZero();
    for (int i = 0; i < 6; ++i)
      for (int j = i; j < 6; ++j) {
        double value;
        if (!(row >> value) || !std::isfinite(value))
          throw std::runtime_error("Expected 21 finite information entries");
        edge.information(i, j) = edge.information(j, i) = value;
      }
    std::string extra;
    if (row >> extra) throw std::runtime_error("Extra graph columns");
    if (g2o_edge) {
      // 本仓库 Session 的 g2o 信息矩阵顺序为平移 xyz、旋转 xyz。
      // 测量已在 sensor 坐标系，重排为 Pose3 顺序即可，无需再次应用外参。
      Matrix6 reordered;
      for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
          reordered(i, j) = edge.information((i + 3) % 6, (j + 3) % 6);
      edge.information = reordered;
    }
    // 信息矩阵需正定才能构造有效高斯噪声模型，并约束全部六个方向。
    if (Eigen::LLT<Matrix6>(edge.information).info() != Eigen::Success)
      throw std::runtime_error("Graph information must be positive definite");
    if (!seen.emplace(edge.loop, std::min(edge.from, edge.to),
                      std::max(edge.from, edge.to))
             .second)
      throw std::runtime_error("Duplicate graph edge");
    edges.push_back(edge);
  }
  if (has_g2o_vertices &&
      std::find(vertices.begin(), vertices.end(), false) != vertices.end())
    throw std::runtime_error(
        "g2o vertex count does not match the Session pose count");
  return edges;
}

void addPoseFactors(gtsam::NonlinearFactorGraph& graph, const Problem& p,
                    const Config& c, bool local_anchor) {
  // 窗口固定首帧以定义局部坐标系，全局图通过软先验消除规范自由度。
  if (local_anchor) {
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        0, p.poses.front(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
  } else if (c.prior) {
    gtsam::Vector6 sigmas;
    sigmas.head<3>().setConstant(c.prior_rotation_sigma);
    sigmas.tail<3>().setConstant(c.prior_translation_sigma);
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        0, p.poses.front(), gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  } else {
    throw std::runtime_error(
        "Global optimization requires the prior factor to fix the gauge");
  }
  for (const auto& edge : p.edges) {
    if ((edge.loop && !c.loop) || (!edge.loop && !c.odometry)) continue;
    // 图文件已给出右局部误差的信息矩阵，直接用于 BetweenFactor 白化。
    gtsam::SharedNoiseModel noise =
        gtsam::noiseModel::Gaussian::Information(edge.information);
    if (edge.loop && c.loop_huber > 0.)
      noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(c.loop_huber), noise);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        edge.from, edge.to, edge.measurement, noise);
  }
}

Poses BALM::optimizeImpl(const Problem& problem) const {
  return solve(problem, false);
}
Poses BALM::optimizeWindow(const Problem& problem) const {
  return solve(problem, true);
}
Poses BALM::solve(const Problem& problem, bool local_anchor) const {
  Stage solve_stage(config_.profiler, config_.profile_context + ".solve",
                    problem.poses.size());
  gtsam::Values values;
  for (size_t i = 0; i < problem.poses.size(); ++i)
    values.insert(i, problem.poses[i]);
  // 外循环更新点与平面的关联，内层 LM 的所有试探步共用当前关联。
  for (int outer = 0; outer < config_.outer_iterations; ++outer) {
    gtsam::NonlinearFactorGraph graph;
    addPoseFactors(graph, problem, config_, local_anchor);
    size_t plane_count = 0;
    Poses current;
    for (size_t i = 0; i < problem.poses.size(); ++i)
      current.push_back(values.at<gtsam::Pose3>(i));
    if (config_.lidar) {
      Stage map_stage(config_.profiler, config_.profile_context + ".map",
                      problem.poses.size());
      VoxelMap map(config_.map);
      map.build(problem.clouds, current);
      for (const auto* leaf : map.leaves())
        graph.emplace_shared<LidarBAFactor>(leaf->moments, config_);
      plane_count = map.leaves().size();
      // 因子已持有统计量副本，离开此作用域释放树节点后再执行稀疏消元。
      if (plane_count == 0)
        std::clog << "Uni-BA warning: no cross-frame planes; checking measured "
                     "pose constraints\n";
    }
    // 按因子键合并连通分量，提前拒绝与首帧锚点断开的位姿。
    // 拓扑连通仍可能存在单平面等几何退化，需由观测条件进一步保证可观性。
    std::vector<size_t> parent(problem.poses.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](size_t id) {
      while (parent[id] != id) id = parent[id];
      return id;
    };
    for (const auto& factor : graph) {
      const auto& keys = factor->keys();
      for (size_t j = 1; j < keys.size(); ++j)
        parent[root(keys[j])] = root(keys[0]);
    }
    std::set<size_t> seen{root(0)};
    size_t components = 1;
    for (size_t i = 1; i < parent.size(); ++i) {
      if (!seen.insert(root(i)).second) continue;
      ++components;
      if (!local_anchor || !config_.component_anchors)
        throw std::runtime_error(
            "Disconnected pose graph at frame " + std::to_string(i) +
            " (frames=" + std::to_string(problem.poses.size()) +
            ", outer=" + std::to_string(outer) + ")");
      // 每个实际因子连通分量拥有自己的坐标基准，不放弃其他可优化分量。
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          i, values.at<gtsam::Pose3>(i),
          gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
    }
    if (components > 1)
      std::clog << "Uni-BA component anchors context="
                << config_.profile_context << " frames=" << problem.poses.size()
                << " components=" << components << " outer=" << outer << '\n';
    gtsam::LevenbergMarquardtParams parameters;
    parameters.setMaxIterations(config_.lm_iterations);
    parameters.setRelativeErrorTol(config_.relative_tolerance);
    // 前后误差在同一固定关联图上比较，避免将重建关联带来的变化当作下降量。
    const double before = graph.error(values);
    {
      Stage lm_stage(config_.profiler, config_.profile_context + ".LM",
                     problem.poses.size());
      values = gtsam::LevenbergMarquardtOptimizer(graph, values, parameters)
                   .optimize();
    }
    if (!local_anchor && !config_.preview_poses.empty()) {
      Poses preview;
      for (size_t i = 0; i < problem.poses.size(); ++i)
        preview.push_back(values.at<gtsam::Pose3>(i));
      writePreview(config_.preview_poses, preview);
    }
    const double after = graph.error(values);
    if (!std::isfinite(after))
      throw std::runtime_error("Nonfinite BA objective");
    std::clog << "Uni-BA frames=" << current.size() << " outer=" << outer
              << " planes=" << plane_count << " cost=" << before << " -> "
              << after << '\n';
    if (!config_.lidar || std::abs(before - after) <=
                              config_.relative_tolerance * std::max(1., before))
      break;
  }
  Poses result;
  for (size_t i = 0; i < problem.poses.size(); ++i)
    result.push_back(values.at<gtsam::Pose3>(i));
  if (local_anchor) {
    const auto anchor = problem.poses.front() * result.front().inverse();
    for (auto& pose : result) pose = anchor * pose;
  }
  return result;
}
}  // namespace uni_ba
