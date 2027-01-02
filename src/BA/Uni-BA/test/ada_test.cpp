#include <iostream>
#include <set>

#include "ada_hba.h"

void require(bool value, const std::string& message) {
  if (!value) throw std::runtime_error(message);
}
int main() {
  try {
    // 对降秩位姿因子核对完整 Logmap 链式导数，覆盖非零误差和非单位姿态。
    gtsam::Values test_values;
    test_values.insert(0, gtsam::Pose3(gtsam::Rot3::RzRyRx(.12, -.09, .2),
                                       Eigen::Vector3d(.5, -.4, .3)));
    test_values.insert(1, gtsam::Pose3(gtsam::Rot3::RzRyRx(-.1, .07, .3),
                                       Eigen::Vector3d(1.2, .5, -.2)));
    gtsam::Matrix projection = gtsam::Matrix::Zero(3, 6);
    projection(0, 0) = 2.;
    projection(0, 4) = .3;
    projection(1, 2) = 1.;
    projection(2, 5) = 3.;
    uni_ba::ProjectedPoseFactor projected(
        0, 1, gtsam::Pose3(gtsam::Rot3::Rz(.15), Eigen::Vector3d(.7, .2, 0.)),
        projection);
    std::vector<gtsam::Matrix> derivatives;
    projected.unwhitenedError(test_values, &derivatives);
    for (size_t key = 0; key < 2; ++key)
      for (int axis = 0; axis < 6; ++axis) {
        gtsam::Vector6 delta = gtsam::Vector6::Zero();
        delta[axis] = 1e-6;
        auto plus = test_values, minus = test_values;
        plus.update(key, test_values.at<gtsam::Pose3>(key).retract(delta));
        minus.update(key, test_values.at<gtsam::Pose3>(key).retract(-delta));
        const gtsam::Vector numeric = (projected.unwhitenedError(plus) -
                                       projected.unwhitenedError(minus)) /
                                      2e-6;
        require((numeric - derivatives[key].col(axis)).norm() < 1e-6,
                "Projected pose Jacobian mismatch");
      }
    uni_ba::Config c;
    c.ada_target = 3;
    c.ada_max_frames = 4;
    c.ada_min_frames = 2;
    uni_ba::AdaHBA algorithm(c);
    std::vector<uni_ba::GeometryLink> links;
    for (size_t i = 0; i < 5; ++i)
      links.push_back({i, i + 1, .1, .8, 5., uni_ba::Matrix6::Identity(),
                       i == 2 ? .001 : 100.});
    const auto groups = algorithm.partition(6, links);
    require(groups.size() == 2, "Weak bridge was not cut");
    std::set<size_t> all;
    for (const auto& group : groups) {
      require(group.size() == 3, "Strong group split");
      all.insert(group.begin(), group.end());
    }
    require(all.size() == 6, "Partition lost nodes");
    auto isolated = algorithm.partition(3, {});
    require(isolated.size() == 3, "Isolated nodes lost");
    std::vector<uni_ba::GeometryLink> complete;
    for (size_t i = 0; i < 10; ++i)
      for (size_t j = i + 1; j < 10; ++j)
        complete.push_back({i, j, .1, .8, 5., uni_ba::Matrix6::Identity(), 1.});
    const auto forced = algorithm.partition(10, complete);
    for (const auto& group : forced)
      require(group.size() <= 4, "Hard budget exceeded");
    // 硬预算二分的后缀可能不连通，星形图可复现旧区域失连问题。
    std::vector<uni_ba::GeometryLink> star;
    for (size_t j = 1; j < 10; ++j)
      star.push_back({0, j, .1, .8, 3., uni_ba::Matrix6::Identity(), 1.});
    const auto star_groups = algorithm.partition(10, star);
    for (const auto& group : star_groups) {
      std::set<size_t> allowed(group.begin(), group.end()),
          visited{group.front()};
      std::vector<size_t> queue{group.front()};
      for (size_t k = 0; k < queue.size(); ++k)
        for (const auto& edge : star) {
          const size_t other = edge.from == queue[k] ? edge.to
                               : edge.to == queue[k] ? edge.from
                                                     : 10;
          if (allowed.count(other) && visited.insert(other).second)
            queue.push_back(other);
        }
      require(visited.size() == group.size(),
              "Hard split emitted disconnected region");
    }
    uni_ba::Problem problem;
    for (int frame = 0; frame < 6; ++frame) {
      problem.poses.emplace_back(gtsam::Rot3(),
                                 Eigen::Vector3d(.05 * frame, 0., 0.));
      uni_ba::Cloud cloud;
      for (int x = -8; x <= 8; ++x)
        for (int y = -8; y <= 8; ++y) {
          cloud.emplace_back(x * .12 - .05 * frame, y * .12, 0.);
          cloud.emplace_back(-.05 * frame, x * .12, y * .12);
          cloud.emplace_back(x * .12 - .05 * frame, 0., y * .12);
        }
      problem.clouds.push_back(cloud);
      if (frame)
        problem.edges.push_back(
            {size_t(frame - 1), size_t(frame), false,
             gtsam::Pose3(gtsam::Rot3(), Eigen::Vector3d(.05, 0., 0.)),
             uni_ba::Matrix6::Identity() * 100.});
    }
    c.odometry = true;
    c.outer_iterations = 2;
    c.ada_samples = 500;
    c.hierarchy = std::make_shared<uni_ba::HierarchyTrace>();
    c.threads = 2;
    const auto geometry = uni_ba::AdaHBA(c).geometryGraph(problem);
    auto serial_config = c;
    serial_config.threads = 1;
    const auto serial_geometry =
        uni_ba::AdaHBA(serial_config).geometryGraph(problem);
    require(geometry.size() == serial_geometry.size(),
            "Parallel geometry changed edge count");
    for (size_t i = 0; i < geometry.size(); ++i)
      require(geometry[i].from == serial_geometry[i].from &&
                  geometry[i].to == serial_geometry[i].to &&
                  (geometry[i].information - serial_geometry[i].information)
                          .norm() < 1e-8,
              "Parallel geometry changed information/order");
    require(!geometry.empty(), "No validated geometric edges");
    for (const auto& edge : geometry) {
      require(
          edge.divergence <= c.ada_divergence && edge.support >= c.ada_support,
          "Invalid geometry gating");
      require(edge.effective_rank >= 1. && edge.effective_rank <= 6.00001,
              "Invalid effective rank");
    }
    auto separated = problem;
    for (auto& point : separated.clouds.back())
      point += Eigen::Vector3d(1000., 0., 0.);
    const auto sparse_geometry = uni_ba::AdaHBA(c).geometryGraph(separated);
    for (const auto& edge : sparse_geometry)
      require(edge.from != separated.poses.size() - 1 &&
                  edge.to != separated.poses.size() - 1,
              "Unsupported scan passed divergence validation");
    const auto result = uni_ba::AdaHBA(c).optimize(problem);
    require(result.size() == 6, "Adaptive solve lost frames");
    for (size_t i = 0; i < result.size(); ++i)
      require(gtsam::Pose3::Logmap(problem.poses[i].between(result[i])).norm() <
                  .02,
              "Adaptive solve drifted on exact input");
    require(!c.hierarchy->regions.empty(), "Missing hierarchy records");
    auto disconnected = problem;
    disconnected.edges.clear();
    for (auto& cloud : disconnected.clouds) cloud.clear();
    uni_ba::Config component_config = c;
    component_config.lidar = false;
    component_config.component_anchors = true;
    auto fixed = uni_ba::BALM(component_config).optimizeWindow(disconnected);
    for (size_t i = 0; i < fixed.size(); ++i)
      require(
          gtsam::Pose3::Logmap(disconnected.poses[i].between(fixed[i])).norm() <
              1e-9,
          "Disconnected gauges changed input poses");
    std::cout << "Ada-HBA partition, budget, geometry, solve and lineage "
                 "checks passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
