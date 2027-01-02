#include "ada_hba.h"

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/PriorFactor.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Eigenvalues>
#include <atomic>
#include <functional>
#include <future>
#include <iostream>
#include <map>
#include <numeric>
#include <optional>
#include <set>

namespace uni_ba {
namespace {
using Tree = pcl::KdTreeFLANN<pcl::PointXYZ>;
/*
 * @brief 保存有界源采样、完整目标搜索点云及按需估计的目标法向量。
 */
struct Samples {
  pcl::PointCloud<pcl::PointXYZ>::Ptr world{new pcl::PointCloud<pcl::PointXYZ>};
  std::map<int, Eigen::Vector3d> normals;  // 目标点索引对应的世界系法向量缓存。
  std::shared_ptr<Tree> tree{new Tree};
};
Eigen::Matrix3d crossMatrix(const Eigen::Vector3d& p) {
  Eigen::Matrix3d m;
  m << 0., -p.z(), p.y(), p.z(), 0., -p.x(), -p.y(), p.x(), 0.;
  return m;
}
// 截断半正态的归一化常数依赖 sigma，M 步用一维黄金分割求极大值。
std::pair<double, std::vector<double>> mixture(
    const std::vector<double>& distances, double cutoff) {
  double sigma = cutoff / 3., probability = .5;
  std::vector<double> posterior(distances.size());
  for (int iteration = 0; iteration < 20; ++iteration) {
    double mass = 0., squares = 0.;
    for (size_t k = 0; k < distances.size(); ++k) {
      const double density = std::sqrt(2. / M_PI) / sigma *
                             std::exp(-.5 * std::pow(distances[k] / sigma, 2)) /
                             std::erf(cutoff / (std::sqrt(2.) * sigma));
      posterior[k] = probability * density /
                     (probability * density + (1. - probability) / cutoff);
      mass += posterior[k];
      squares += posterior[k] * distances[k] * distances[k];
    }
    if (mass < 1e-10) break;
    probability = std::clamp(mass / distances.size(), 1e-6, 1. - 1e-6);
    auto objective = [&](double value) {
      return mass * std::log(value) + squares / (2. * value * value) +
             mass * std::log(std::erf(cutoff / (std::sqrt(2.) * value)));
    };
    double low = std::min(.01, cutoff * .1), high = cutoff * 10.;
    for (int step = 0; step < 45; ++step) {
      const double left = high - (high - low) * .61803398875;
      const double right = low + (high - low) * .61803398875;
      if (objective(left) < objective(right))
        high = right;
      else
        low = left;
    }
    sigma = .5 * (low + high);
  }
  // 使用最终参数重算 E 步，保证信息权重与输出尺度一致。
  for (size_t k = 0; k < distances.size(); ++k) {
    const double density = std::sqrt(2. / M_PI) / sigma *
                           std::exp(-.5 * std::pow(distances[k] / sigma, 2)) /
                           std::erf(cutoff / (std::sqrt(2.) * sigma));
    posterior[k] = probability * density /
                   (probability * density + (1. - probability) / cutoff);
  }
  return {sigma, posterior};
}
// 分别记录局部修正和上层传播的高度增量，区分漂移的产生阶段。
void logPoseDelta(const std::string& stage, int level, const Poses& before,
                  const Poses& after) {
  std::vector<double> heights;
  double translation = 0.;
  for (size_t i = 0; i < before.size(); ++i) {
    const auto delta = after[i].translation() - before[i].translation();
    heights.push_back(std::abs(delta.z()));
    translation += delta.norm();
  }
  std::sort(heights.begin(), heights.end());
  std::clog << "Ada-HBA pose_delta stage=" << stage << " level=" << level
            << " nodes=" << before.size()
            << " z_p95=" << heights[size_t(.95 * (heights.size() - 1))]
            << " z_max=" << heights.back()
            << " translation_mean=" << translation / before.size() << '\n';
}
}  // namespace

ProjectedPoseFactor::ProjectedPoseFactor(size_t from, size_t to,
                                         gtsam::Pose3 measurement,
                                         gtsam::Matrix projection)
    : NoiseModelFactor(
          gtsam::noiseModel::Isotropic::Sigma(projection.rows(), 1.),
          gtsam::KeyVector{from, to}),
      measurement_(std::move(measurement)),
      projection_(std::move(projection)) {}

gtsam::Vector ProjectedPoseFactor::unwhitenedError(
    const gtsam::Values& values, gtsam::OptionalMatrixVecType jacobians) const {
  const auto& from = values.at<gtsam::Pose3>(keys()[0]);
  const auto& to = values.at<gtsam::Pose3>(keys()[1]);
  Matrix6 h_from, h_to, h_log;
  const auto predicted = from.between(to, h_from, h_to);
  const auto error =
      gtsam::Pose3::Logmap(measurement_.inverse() * predicted, h_log);
  if (jacobians) {
    jacobians->resize(2);
    (*jacobians)[0] = projection_ * h_log * h_from;
    (*jacobians)[1] = projection_ * h_log * h_to;
  }
  return projection_ * error;
}

std::vector<GeometryLink> AdaHBA::geometryGraph(
    const Problem& p, const Poses* override_poses,
    const std::vector<size_t>* owners) const {
  Stage stage(config_.profiler, config_.profile_context + ".geometry",
              p.poses.size());
  const auto& poses = override_poses ? *override_poses : p.poses;
  std::vector<Cloud> source_samples(poses.size());
  pcl::PointCloud<pcl::PointXYZ>::Ptr centers(
      new pcl::PointCloud<pcl::PointXYZ>);
  std::vector<double> travel(poses.size(), 0.);
  for (size_t i = 0; i < poses.size(); ++i) {
    if (i)
      travel[i] = travel[i - 1] +
                  (poses[i].translation() - poses[i - 1].translation()).norm();
    const auto t = poses[i].translation();
    centers->push_back(pcl::PointXYZ(t.x(), t.y(), t.z()));
    const size_t step =
        std::max<size_t>(1, (p.clouds[i].size() + config_.ada_samples - 1) /
                                config_.ada_samples);
    for (size_t k = 0; k < p.clouds[i].size(); k += step)
      source_samples[i].push_back(p.clouds[i][k]);
  }
  // 同一目标帧的全部候选共享一棵树与法向缓存，处理完即释放。
  auto make_target = [&](size_t id) {
    auto target = std::make_shared<Samples>();
    target->world->reserve(p.clouds[id].size());
    for (const auto& point : p.clouds[id]) {
      const auto q = poses[id].transformFrom(point);
      target->world->push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    target->tree->setInputCloud(target->world);
    return target;
  };
  Tree spatial;
  spatial.setInputCloud(centers);
  std::set<std::pair<size_t, size_t>> candidates;
  for (size_t i = 0; i < poses.size(); ++i) {
    std::vector<int> ids;
    std::vector<float> distances;
    spatial.radiusSearch((*centers)[i], config_.ada_max_radius, ids, distances);
    int accepted = 0;
    for (size_t k = 0; k < ids.size() && accepted < config_.ada_neighbors;
         ++k) {
      const size_t j = ids[k];
      if (i == j || (owners && (*owners)[i] != (*owners)[j])) continue;
      const double radius =
          std::min(config_.ada_max_radius,
                   config_.ada_radius +
                       config_.ada_drift * std::hypot(travel[i], travel[j]));
      if (distances[k] > radius * radius) continue;
      candidates.emplace(std::min(i, j), std::max(i, j));
      ++accepted;
    }
  }
  auto evaluate_pair = [&](const std::pair<size_t, size_t>& pair,
                           const std::shared_ptr<Samples>& target)
      -> std::optional<GeometryLink> {
    const auto& source = source_samples[pair.first];
    std::vector<double> distances;
    std::vector<Eigen::Matrix<double, 1, 6>> jacobians;
    std::vector<int> ids(1);
    std::vector<float> squared(1);
    for (size_t k = 0; k < source.size(); ++k) {
      const auto world = poses[pair.first].transformFrom(source[k]);
      const pcl::PointXYZ query(world.x(), world.y(), world.z());
      if (!target->tree->nearestKSearch(query, 1, ids, squared) ||
          squared[0] > config_.ada_distance * config_.ada_distance)
        continue;
      // 目标法向量使用完整降采样云的局部邻域，避免稀疏源采样破坏平面结构。
      if (!target->normals.count(ids[0])) {
        std::vector<int> neighbors;
        std::vector<float> neighbor_distances;
        Eigen::Vector3d normal = Eigen::Vector3d::Zero();
        if (target->tree->nearestKSearch((*target->world)[ids[0]], 10,
                                         neighbors, neighbor_distances) >= 5) {
          FrameMoments moments;
          for (int id : neighbors)
            moments.add((*target->world)[id].getVector3fMap().cast<double>());
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(
              moments.scatter / double(moments.count));
          if (es.eigenvalues()[1] > 1e-8 &&
              es.eigenvalues()[0] < .1 * es.eigenvalues()[1])
            normal = es.eigenvectors().col(0);
        }
        target->normals.emplace(ids[0], normal);
      }
      const auto& normal = target->normals.at(ids[0]);
      if (normal.squaredNorm() < .5) continue;
      distances.push_back(std::sqrt(squared[0]));
      Eigen::Matrix<double, 3, 6> j;
      const auto rotation = poses[pair.first].rotation().matrix();
      j.leftCols<3>() = -rotation * crossMatrix(source[k]);
      j.rightCols<3>() = rotation;
      jacobians.push_back(normal.transpose() * j);
    }
    if (distances.size() < 6) return std::nullopt;
    const auto fit = mixture(distances, config_.ada_distance);
    const double mass =
        std::accumulate(fit.second.begin(), fit.second.end(), 0.);
    const double support = mass / double(source.size());
    const double divergence = fit.first / std::sqrt(std::max(support, 1e-12));
    if (support < config_.ada_support || divergence > config_.ada_divergence)
      return std::nullopt;
    Matrix6 information = Matrix6::Zero();
    for (size_t k = 0; k < jacobians.size(); ++k)
      information += fit.second[k] * jacobians[k].transpose() * jacobians[k] /
                     (fit.first * fit.first);
    Matrix6 scale = Matrix6::Identity();
    scale.topLeftCorner<3, 3>() /= config_.ada_length;
    const Matrix6 normalized = scale.transpose() * information * scale;
    Eigen::SelfAdjointEigenSolver<Matrix6> es(normalized);
    const auto eigenvalues = es.eigenvalues().cwiseMax(0.).eval();
    const double trace = eigenvalues.sum();
    if (trace <= 1e-12) return std::nullopt;
    double entropy = 0.;
    for (double value : eigenvalues)
      if (value > 0.) entropy -= value / trace * std::log(value / trace);
    const double rank = std::exp(entropy);
    const double weight = trace / 6. * std::pow(rank / 6., config_.ada_beta);
    return GeometryLink{pair.first, pair.second, divergence, support,
                        rank,       information, weight};
  };
  std::map<size_t, std::vector<std::pair<size_t, size_t>>> grouped;
  for (const auto& pair : candidates) grouped[pair.second].push_back(pair);
  std::vector<size_t> target_ids;
  for (const auto& entry : grouped) target_ids.push_back(entry.first);
  std::vector<std::vector<GeometryLink>> job_results(target_ids.size());
  std::atomic<size_t> next_target{0}, live_points{0}, peak_points{0};
  const size_t workers =
      std::min({size_t(config_.threads), size_t(config_.ada_cache_frames),
                target_ids.size()});
  std::vector<std::future<void>> jobs;
  for (size_t worker = 0; worker < workers; ++worker) {
    jobs.push_back(std::async(std::launch::async, [&]() {
      for (size_t job = next_target.fetch_add(1); job < target_ids.size();
           job = next_target.fetch_add(1)) {
        const auto id = target_ids[job];
        auto target = make_target(id);
        const auto count = target->world->size();
        const size_t live = live_points.fetch_add(count) + count;
        size_t peak = peak_points.load();
        while (live > peak && !peak_points.compare_exchange_weak(peak, live)) {
        }
        for (const auto& pair : grouped.at(id)) {
          auto link = evaluate_pair(pair, target);
          if (link) job_results[job].push_back(std::move(*link));
        }
        target.reset();
        live_points.fetch_sub(count);
      }
    }));
  }
  for (auto& job : jobs) job.get();
  std::vector<GeometryLink> result;
  for (auto& group : job_results)
    result.insert(result.end(), std::make_move_iterator(group.begin()),
                  std::make_move_iterator(group.end()));
  // 恢复原候选顺序，使并行验证不改变图权重累加与分区结果。
  std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) {
    return std::tie(a.from, a.to) < std::tie(b.from, b.to);
  });
  const size_t built_targets = target_ids.size();
  size_t sample_count = 0;
  for (const auto& sample : source_samples) sample_count += sample.size();
  if (config_.profiler) {
    config_.profiler->record("inventory",
                             config_.profile_context + ".source_samples", 0.,
                             poses.size(), sample_count);
    config_.profiler->record("inventory",
                             config_.profile_context + ".target_cache_peak", 0.,
                             workers, peak_points.load());
  }
  std::clog << "Ada-HBA cache context=" << config_.profile_context
            << " builds=" << built_targets << " source_points=" << sample_count
            << " peak_target_points=" << peak_points.load() << '\n';
  return result;
}

std::vector<std::vector<size_t>> AdaHBA::partition(
    size_t count, const std::vector<GeometryLink>& links) const {
  std::vector<std::vector<size_t>> output;
  std::function<void(std::vector<size_t>)> divide =
      [&](std::vector<size_t> nodes) {
        std::set<size_t> membership(nodes.begin(), nodes.end());
        std::map<size_t, size_t> component;
        for (auto id : nodes) component[id] = id;
        auto component_root = [&](size_t id) {
          while (component.at(id) != id) id = component.at(id);
          return id;
        };
        for (const auto& edge : links)
          if (membership.count(edge.from) && membership.count(edge.to))
            component[component_root(edge.to)] = component_root(edge.from);
        std::map<size_t, std::vector<size_t>> connected;
        for (auto id : nodes) connected[component_root(id)].push_back(id);
        if (connected.size() > 1) {
          for (auto& part : connected) divide(std::move(part.second));
          return;
        }
        if (nodes.size() <= size_t(config_.ada_target)) {
          output.push_back(std::move(nodes));
          return;
        }
        std::set<size_t> inside(nodes.begin(), nodes.end());
        std::vector<double> weights;
        for (const auto& edge : links)
          if (inside.count(edge.from) && inside.count(edge.to))
            weights.push_back(edge.weight);
        std::sort(weights.begin(), weights.end());
        double best = std::numeric_limits<double>::infinity();
        std::vector<std::vector<size_t>> best_parts;
        // 扫描几何边权阈值产生连通区域，按完整原图计算 Normalized Cut。
        for (int trial = 0; trial < 12 && !weights.empty(); ++trial) {
          const double threshold = weights[(weights.size() - 1) * trial / 11];
          std::vector<size_t> parent(count);
          std::iota(parent.begin(), parent.end(), 0);
          auto root = [&](size_t id) {
            while (parent[id] != id) id = parent[id];
            return id;
          };
          for (const auto& edge : links)
            if (inside.count(edge.from) && inside.count(edge.to) &&
                edge.weight > threshold)
              parent[root(edge.to)] = root(edge.from);
          std::map<size_t, std::vector<size_t>> groups;
          for (auto node : nodes) groups[root(node)].push_back(node);
          if (groups.size() < 2) continue;
          bool valid = true;
          double score = 0.;
          for (const auto& group : groups) {
            if (group.second.size() < size_t(config_.ada_min_frames)) {
              valid = false;
              break;
            }
            double cut = 0., volume = 0.;
            const size_t label = group.first;
            for (const auto& edge : links) {
              const bool a =
                  inside.count(edge.from) && root(edge.from) == label;
              const bool b = inside.count(edge.to) && root(edge.to) == label;
              if (a) volume += edge.weight;
              if (b) volume += edge.weight;
              if (a != b) cut += edge.weight;
            }
            if (volume <= 0.) {
              valid = false;
              break;
            }
            score += cut / volume;
          }
          if (valid && score < best) {
            best = score;
            best_parts.clear();
            for (auto& group : groups)
              best_parts.push_back(std::move(group.second));
          }
        }
        if (!best_parts.empty()) {
          for (auto& part : best_parts) divide(std::move(part));
          return;
        }
        if (nodes.size() <= size_t(config_.ada_max_frames)) {
          output.push_back(std::move(nodes));
          return;
        }
        // 缺少弱边界仍超过硬预算时，以图邻接优先遍历二分，保证单次 BA 可控。
        std::vector<size_t> ordered;
        std::set<size_t> remaining(nodes.begin(), nodes.end());
        while (!remaining.empty()) {
          std::vector<size_t> queue{*remaining.begin()};
          remaining.erase(queue.front());
          for (size_t k = 0; k < queue.size(); ++k) {
            ordered.push_back(queue[k]);
            for (const auto& edge : links) {
              const size_t other = edge.from == queue[k] ? edge.to
                                   : edge.to == queue[k] ? edge.from
                                                         : count;
              if (remaining.erase(other)) queue.push_back(other);
            }
          }
        }
        const auto middle = ordered.begin() + ordered.size() / 2;
        divide(std::vector<size_t>(ordered.begin(), middle));
        divide(std::vector<size_t>(middle, ordered.end()));
      };
  // 先按几何图的连通分量划分，孤立帧保留为单节点区域。
  std::vector<size_t> parent(count);
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](size_t id) {
    while (parent[id] != id) id = parent[id];
    return id;
  };
  for (const auto& edge : links) parent[root(edge.to)] = root(edge.from);
  std::map<size_t, std::vector<size_t>> groups;
  for (size_t i = 0; i < count; ++i) groups[root(i)].push_back(i);
  for (auto& group : groups) divide(std::move(group.second));
  return output;
}

Poses AdaHBA::optimizeImpl(const Problem& problem) const {
  std::vector<size_t> owners;
  auto hierarchical = refine(problem, 0, &owners);
  if (!config_.ada_reconcile) return hierarchical;
  return reconcile(problem, hierarchical, owners);
}
Poses AdaHBA::refine(const Problem& p, int level,
                     std::vector<size_t>* leaf_owners) const {
  Stage level_stage(config_.profiler, "ada.L" + std::to_string(level),
                    p.poses.size());
  Config geometry_config = config_;
  geometry_config.profile_context = "ada.L" + std::to_string(level);
  const auto links = AdaHBA(geometry_config).geometryGraph(p);
  std::vector<std::vector<size_t>> regions;
  {
    Stage stage(config_.profiler,
                "ada.L" + std::to_string(level) + ".partition", p.poses.size());
    regions = partition(p.poses.size(), links);
  }
  std::clog << "Ada-HBA level=" << level << " nodes=" << p.poses.size()
            << " geometry_edges=" << links.size()
            << " regions=" << regions.size() << '\n';
  if (config_.hierarchy)
    for (const auto& link : links)
      config_.hierarchy->metrics.push_back(
          std::to_string(level) + "," + std::to_string(link.from) + "," +
          std::to_string(link.to) + "," + std::to_string(link.divergence) +
          "," + std::to_string(link.support) + "," +
          std::to_string(link.effective_rank) + "," +
          std::to_string(link.weight));
  std::vector<Edge> constraints;
  for (const auto& edge : p.edges)
    if ((edge.loop && config_.loop) || (!edge.loop && config_.odometry)) {
      constraints.push_back(edge);
    }
  Config region_config = config_;
  region_config.component_anchors = true;
  Problem upper;
  std::vector<size_t> owner(p.poses.size());
  Poses relative(p.poses.size());
  Poses local_poses = p.poses;
  std::vector<Poses> local_results(regions.size());
  auto optimize_region = [&](size_t r) {
    const auto& nodes = regions[r];
    Problem local;
    std::map<size_t, size_t> indices;
    for (auto id : nodes) {
      indices[id] = local.poses.size();
      local.poses.push_back(p.poses[id]);
      local.clouds.push_back(p.clouds[id]);
    }
    for (auto edge : constraints)
      if (indices.count(edge.from) && indices.count(edge.to)) {
        edge.from = indices.at(edge.from);
        edge.to = indices.at(edge.to);
        local.edges.push_back(edge);
      }
    if (nodes.size() == 1) return local.poses;
    Config local_config = region_config;
    local_config.profile_context =
        "ada.L" + std::to_string(level) + ".R" + std::to_string(r);
    return BALM(local_config).optimizeWindow(local);
  };
  {
    Stage local_stage(config_.profiler,
                      "ada.L" + std::to_string(level) + ".regions",
                      p.poses.size());
    std::atomic<size_t> next_region{0};
    std::vector<std::future<void>> workers;
    for (size_t worker = 0;
         worker < std::min<size_t>(config_.threads, regions.size()); ++worker)
      workers.push_back(std::async(std::launch::async, [&]() {
        for (size_t r = next_region.fetch_add(1); r < regions.size();
             r = next_region.fetch_add(1))
          local_results[r] = optimize_region(r);
      }));
    for (auto& worker : workers) worker.get();
  }
  auto merge_stage = std::make_unique<Stage>(
      config_.profiler, "ada.L" + std::to_string(level) + ".merge",
      p.poses.size());
  for (size_t r = 0; r < regions.size(); ++r) {
    const auto& nodes = regions[r];
    const auto& optimized = local_results[r];
    RegionRecord record{level, {}};
    Cloud merged;
    for (size_t j = 0; j < nodes.size(); ++j) {
      const size_t id = nodes[j];
      owner[id] = r;
      local_poses[id] = optimized[j];
      relative[id] = optimized.front().between(optimized[j]);
      if (p.members.empty())
        record.frames.push_back(id);
      else
        record.frames.insert(record.frames.end(), p.members[id].begin(),
                             p.members[id].end());
      for (const auto& point : p.clouds[id])
        merged.push_back(relative[id].transformFrom(point));
    }
    if (config_.hierarchy) config_.hierarchy->regions.push_back(record);
    upper.members.push_back(record.frames);
    upper.poses.push_back(optimized.front());
    upper.clouds.push_back(downsample(merged, config_.merged_downsample));
  }
  for (auto edge : constraints)
    if (owner[edge.from] != owner[edge.to]) {
      const size_t from = edge.from, to = edge.to;
      edge.from = owner[from];
      edge.to = owner[to];
      edge.measurement =
          relative[from] * edge.measurement * relative[to].inverse();
      const Matrix6 a = relative[to].inverse().AdjointMap();
      edge.information = a.transpose() * edge.information * a;
      upper.edges.push_back(edge);
    }
  logPoseDelta("local", level, p.poses, local_poses);
  merge_stage.reset();
  if (leaf_owners) *leaf_owners = owner;
  Poses corrected = upper.poses;
  if (upper.poses.size() > 1) {
    if (upper.poses.size() < p.poses.size() && level + 1 < config_.levels)
      corrected = AdaHBA(region_config).refine(upper, level + 1);
    else {
      // 停止递归时仅求解测量位姿图，避免重新建立全原始帧 LiDAR 图。
      Config graph = region_config;
      graph.lidar = false;
      graph.preview_poses.clear();
      if (!upper.edges.empty()) corrected = BALM(graph).optimizeWindow(upper);
    }
  }
  Poses result(p.poses.size());
  for (size_t i = 0; i < result.size(); ++i)
    result[i] = corrected[owner[i]] * relative[i];
  logPoseDelta("propagated", level, p.poses, result);
  return result;
}
Poses AdaHBA::reconcile(const Problem& problem, const Poses& hierarchical,
                        const std::vector<size_t>& owners) const {
  Stage stage(config_.profiler, "ada.reconcile", problem.poses.size());
  // 只从共同参与过底层 BA 的帧对重估几何信息，避免把未配准的初值当测量。
  Config metric = config_;
  metric.profile_context = "ada.post";
  const auto links =
      AdaHBA(metric).geometryGraph(problem, &hierarchical, &owners);
  gtsam::NonlinearFactorGraph graph;
  addPoseFactors(graph, problem, config_, false);
  gtsam::Values values;
  gtsam::Vector6 sigmas;
  sigmas.head<3>().setConstant(config_.ada_rotation_prior);
  sigmas.tail<3>().setConstant(config_.ada_translation_prior);
  for (size_t i = 0; i < problem.poses.size(); ++i) {
    values.insert(i, problem.poses[i]);
    // 这是已粗对齐输入轨迹的信赖正则，不代表新增高度或重力观测。
    if (i && config_.ada_rotation_prior > 0. &&
        config_.ada_translation_prior > 0.)
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          i, problem.poses[i], gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  }
  Matrix6 scale = Matrix6::Identity();
  scale.topLeftCorner<3, 3>() /= config_.ada_length;
  size_t ranks = 0;
  for (const auto& link : links) {
    const Matrix6 normalized = scale.transpose() * link.information * scale;
    Eigen::SelfAdjointEigenSolver<Matrix6> es(normalized);
    const double threshold =
        config_.ada_observability * es.eigenvalues().maxCoeff();
    std::vector<int> directions;
    for (int k = 0; k < 6; ++k)
      if (es.eigenvalues()[k] > std::max(threshold, 1e-12))
        directions.push_back(k);
    if (directions.empty()) continue;
    gtsam::Matrix projection(directions.size(), 6);
    for (size_t row = 0; row < directions.size(); ++row) {
      const int k = directions[row];
      projection.row(row) = std::sqrt(std::min(es.eigenvalues()[k],
                                               config_.ada_information_cap)) *
                            es.eigenvectors().col(k).transpose() *
                            scale.inverse();
    }
    // 信息在源帧右扰动中表达，因此该相对因子的终点选择源帧。
    graph.emplace_shared<ProjectedPoseFactor>(
        link.to, link.from,
        hierarchical[link.to].between(hierarchical[link.from]), projection);
    ranks += directions.size();
  }
  std::clog << "Ada-HBA reconciliation post_edges=" << links.size()
            << " retained_directions=" << ranks << '\n';
  gtsam::LevenbergMarquardtParams parameters;
  parameters.setMaxIterations(std::max(20, config_.lm_iterations));
  parameters.setRelativeErrorTol(config_.relative_tolerance);
  {
    Stage lm(config_.profiler, "ada.reconcile.LM", problem.poses.size(),
             graph.size());
    values = gtsam::LevenbergMarquardtOptimizer(graph, values, parameters)
                 .optimize();
  }
  Poses result;
  for (size_t i = 0; i < problem.poses.size(); ++i)
    result.push_back(values.at<gtsam::Pose3>(i));
  logPoseDelta("reconciled", -1, problem.poses, result);
  return result;
}

}  // namespace uni_ba
