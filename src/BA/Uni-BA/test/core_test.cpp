#include "hba.h"
#include <gtsam/slam/BetweenFactor.h>
#include <filesystem>
#include <chrono>
#include <fstream>
#include <iostream>

using namespace uni_ba;
void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
Problem fixture(size_t count) {
  Problem p;
  Cloud world;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y) {
      world.emplace_back(x*.12, y*.12, 0.);
      world.emplace_back(0., x*.12, y*.12);
      world.emplace_back(x*.12, 0., y*.12);
    }
  for (size_t i = 0; i < count; ++i) {
    const gtsam::Pose3 truth(gtsam::Rot3(), Eigen::Vector3d(.03*i,0.,0.));
    Cloud cloud;
    for (const auto& point : world) cloud.push_back(truth.transformTo(point));
    p.clouds.push_back(cloud);
    gtsam::Vector6 delta = gtsam::Vector6::Zero();
    if (i) delta << .008, -.005, .006, .015, -.01, .012;
    p.poses.push_back(truth.retract(delta));
    if (i) {
      const gtsam::Pose3 previous(gtsam::Rot3(), Eigen::Vector3d(.03*(i-1),0.,0.));
      p.edges.push_back({i-1,i,false,previous.between(truth),Matrix6::Identity()*100.});
    }
  }
  return p;
}
int main() {
  try {
    // 验证 g2o 的所有信息块都按平移、旋转顺序完整重排，包括交叉项。
    const auto graph_path = std::filesystem::temp_directory_path() /
        ("uni-ba-graph-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    Matrix6 original = Matrix6::Identity();
    original.diagonal() << 100., 200., 300., 400., 500., 600.;
    original(0,4) = original(4,0) = 3.;
    {
      std::ofstream file(graph_path);
      file << "VERTEX_SE3:QUAT 0 0 0 0 0 0 0 1\n"
              "VERTEX_SE3:QUAT 1 1 0 0 0 0 0 1\n"
              "EDGE_SE3:QUAT 0 1 1 0 0 0 0 0 1";
      for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) file << ' ' << original(i,j);
      file << '\n';
    }
    const auto imported = readGraph(graph_path.string(), 2);
    std::filesystem::remove(graph_path);
    require(imported.size() == 1 && !imported[0].loop, "g2o odometry classification failed");
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j)
        require(imported[0].information(i,j) == original((i+3)%6,(j+3)%6), "g2o information reorder failed");
    Config c;
    c.outer_iterations = 3; c.lm_iterations = 15;
    auto p = fixture(4);
    // Nonidentity rotations exercise right-tangent translation derivatives.
    gtsam::Values values;
    for (size_t i = 0; i < p.poses.size(); ++i)
      values.insert(i, p.poses[i] * gtsam::Pose3(gtsam::Rot3::RzRyRx(.12+.01*i,-.04+.005*i,.06-.004*i), Eigen::Vector3d(.1,.2,-.1)));
    std::vector<FrameMoments> moments;
    for (size_t frame = 0; frame < 3; ++frame) {
      FrameMoments moment;
      moment.frame = frame;
      for (int x = -5; x <= 5; ++x)
        for (int y = -5; y <= 5; ++y)
          moment.add(Eigen::Vector3d(x*.1, y*.1, .001*std::sin(x+y+frame)));
      moment.finish(); moments.push_back(moment);
    }
    LidarBAFactor factor(moments, c);
    std::vector<gtsam::Matrix> analytical;
    const auto residual = factor.unwhitenedError(values, &analytical);
    for (size_t frame = 0; frame < moments.size(); ++frame) {
      for (int axis = 0; axis < 6; ++axis) {
        gtsam::Vector6 step = gtsam::Vector6::Zero(); step[axis] = 1e-6;
        auto plus = values, minus = values;
        plus.update(frame, values.at<gtsam::Pose3>(frame).retract(step));
        minus.update(frame, values.at<gtsam::Pose3>(frame).retract(-step));
        const gtsam::Vector numeric = (factor.unwhitenedError(plus)-factor.unwhitenedError(minus))/(2e-6);
        require((numeric-analytical[frame].col(axis)).norm() < 1e-5, "Plane Jacobian mismatch");
      }
    }
    // Verify the compressed residual exactly represents all original points.
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    double n = 0.;
    for (const auto& m : moments) { mean += double(m.count)*values.at<gtsam::Pose3>(m.frame).transformFrom(m.mean); n+=m.count; }
    mean /= n;
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& m : moments) {
      const auto pose = values.at<gtsam::Pose3>(m.frame);
      const Eigen::Vector3d d = pose.transformFrom(m.mean)-mean;
      const Eigen::Matrix3d r = pose.rotation().matrix();
      cov += double(m.count)*(r*m.root*m.root.transpose()*r.transpose()+d*d.transpose())/n;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    require(std::abs(residual.squaredNorm()-n*es.eigenvalues()[0]) < 1e-9, "Eigenvalue objective mismatch");
    c.weight_mode = "uniform";
    require(std::abs(LidarBAFactor(moments,c).unwhitenedError(values).squaredNorm()-es.eigenvalues()[0]) < 1e-9,
            "Uniform weight mismatch");
    c.weight_mode = "point_count";
    VoxelMap map(c.map); map.build(p.clouds, p.poses);
    require(!map.leaves().empty(), "Octree plane extraction failed");
    c.odometry = true;
    const auto result = BALM(c).optimize(p);
    double before = 0., after = 0.;
    for (size_t i = 0; i < result.size(); ++i) {
      const gtsam::Pose3 pose(gtsam::Rot3(), Eigen::Vector3d(.03*i,0.,0.));
      before += gtsam::Pose3::Logmap(pose.between(p.poses[i])).squaredNorm();
      after += gtsam::Pose3::Logmap(pose.between(result[i])).squaredNorm();
    }
    require(after < before*.1, "Joint BA did not recover geometry");
    c.window_size = 3; c.stride = 2; c.levels = 3; c.threads = 2;
    auto longer = fixture(9);
    const auto hierarchical = HBA(c).optimize(longer);
    require(hierarchical.size() == longer.poses.size(), "HBA lost tail frames");
    for (size_t i = 0; i < hierarchical.size(); ++i) {
      const gtsam::Pose3 pose(gtsam::Rot3(), Eigen::Vector3d(.03*i,0.,0.));
      require(gtsam::Pose3::Logmap(pose.between(hierarchical[i])).norm() < .01, "HBA recovery failed");
    }
    // 显式开启收尾时仍需恢复完整原始帧轨迹，保持可选路径可用。
    c.final_global_ba = true;
    const auto refined = HBA(c).optimize(longer);
    require(refined.size() == longer.poses.size(), "Optional global BA lost frames");
    c.lidar = false; c.loop = true;
    p.edges.push_back({0,3,true,gtsam::Pose3(gtsam::Rot3(),Eigen::Vector3d(.09,0.,0.)),Matrix6::Identity()*100.});
    const auto graph_only = BALM(c).optimize(p);
    require((graph_only.back().translation()-Eigen::Vector3d(.09,0.,0.)).norm() < 1e-4, "Graph-only solve failed");
    p.edges.clear();
    bool disconnected = false;
    try { BALM(c).optimize(p); } catch (const std::runtime_error&) { disconnected = true; }
    require(disconnected, "Disconnected graph accepted");
    std::cout << "Passed objective, analytical Jacobians, octree, BALM, HBA tail, four factors and connectivity checks\n";
    return 0;
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
