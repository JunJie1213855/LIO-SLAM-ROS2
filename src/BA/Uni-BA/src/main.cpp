#include "hba.h"
#include "session_input.hpp"
#include <rclcpp/rclcpp.hpp>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("uni_ba");
  int status = 0;
  try {
    // 将 ROS 参数集中转换为求解器配置，读取完毕后统一校验数值范围。
    uni_ba::Config c;
    c.preview_poses = node->declare_parameter("preview_poses", c.preview_poses);
    const auto algorithm = node->declare_parameter("algorithm", "balm");
    const auto session = node->declare_parameter("session_dir", "");
    const auto output = node->declare_parameter("output_dir", "");
    auto graph_path = node->declare_parameter("graph_file", "");
    const bool save_map = node->declare_parameter("save_map", true);
    c.prior = node->declare_parameter("factors.prior_enabled", c.prior);
    c.odometry = node->declare_parameter("factors.odometry_enabled", c.odometry);
    c.loop = node->declare_parameter("factors.loop_enabled", c.loop);
    c.lidar = node->declare_parameter("factors.lidar_ba_enabled", c.lidar);
    c.lidar_sigma = node->declare_parameter("factors.lidar_sigma", c.lidar_sigma);
    c.loop_huber = node->declare_parameter("factors.loop_huber", c.loop_huber);
    c.lidar_huber = node->declare_parameter("factors.lidar_huber", c.lidar_huber);
    c.prior_rotation_sigma = node->declare_parameter("factors.prior_rotation_sigma", c.prior_rotation_sigma);
    c.prior_translation_sigma = node->declare_parameter("factors.prior_translation_sigma", c.prior_translation_sigma);
    c.weight_mode = node->declare_parameter("factors.lidar_weight_mode", c.weight_mode);
    c.map.voxel_size = node->declare_parameter("voxelmap.voxel_size", c.map.voxel_size);
    c.map.max_depth = node->declare_parameter("voxelmap.max_depth", c.map.max_depth);
    c.map.min_points = node->declare_parameter("voxelmap.min_points", c.map.min_points);
    c.map.min_frames = node->declare_parameter("voxelmap.min_frames", c.map.min_frames);
    c.map.eigen_ratio = node->declare_parameter("voxelmap.eigen_ratio", c.map.eigen_ratio);
    c.map.min_eigen_gap = node->declare_parameter("voxelmap.min_eigen_gap", c.map.min_eigen_gap);
    c.outer_iterations = node->declare_parameter("solver.max_outer_iterations", c.outer_iterations);
    c.lm_iterations = node->declare_parameter("solver.max_lm_iterations", c.lm_iterations);
    c.relative_tolerance = node->declare_parameter("solver.relative_cost_tolerance", c.relative_tolerance);
    c.downsample = node->declare_parameter("downsample_size", c.downsample);
    c.levels = node->declare_parameter("hba.levels", c.levels);
    c.window_size = node->declare_parameter("hba.window_size", c.window_size);
    c.stride = node->declare_parameter("hba.stride", c.stride);
    c.threads = node->declare_parameter("hba.threads", c.threads);
    c.final_global_ba = node->declare_parameter("hba.final_global_ba", c.final_global_ba);
    c.merged_downsample = node->declare_parameter("hba.merged_downsample_size", c.merged_downsample);
    uni_ba::validate(c);
    if (algorithm != "balm" && algorithm != "hba") throw std::runtime_error("algorithm must be balm or hba");
    if (session.empty()) throw std::runtime_error("session_dir is required");
    if (!c.prior) throw std::runtime_error("Enable prior to fix the global gauge");
    ba_session::Input input(session);
    uni_ba::Problem problem;
    // 请求测量约束且未指定图文件时，直接读取同一 Session 保存的原始测量。
    if (graph_path.empty() && (c.odometry || c.loop)) {
      const auto saved_graph = input.root / "posegraph.g2o";
      if (std::filesystem::is_regular_file(saved_graph)) {
        graph_path = saved_graph.string();
        node->set_parameter(rclcpp::Parameter("graph_file", graph_path));
        RCLCPP_INFO(node->get_logger(), "Using Session measurements: %s", graph_path.c_str());
      }
    }
    problem.edges = uni_ba::readGraph(graph_path, input.poses.size());
    size_t odometry = 0, loops = 0;
    for (const auto& edge : problem.edges) { if (edge.loop) ++loops; else ++odometry; }
    // 因子开关开启时要求真实测量存在，避免误以为轨迹文件包含原始观测。
    if ((c.odometry && !odometry) || (c.loop && !loops))
      throw std::runtime_error("Enabled odometry/loop factors require corresponding graph_file observations");
    // 优化点云保留在各自雷达坐标系，过滤非有限点后进行体素降采样。
    for (size_t i = 0; i < input.poses.size(); ++i) {
      problem.poses.emplace_back(input.poses[i]);
      pcl::PointCloud<pcl::PointXYZI> cloud;
      if (pcl::io::loadPCDFile(input.scans[i], cloud) != 0) throw std::runtime_error("Cannot load " + input.scans[i]);
      uni_ba::Cloud points;
      for (const auto& point : cloud) {
        Eigen::Vector3d p(point.x, point.y, point.z);
        if (p.allFinite()) points.push_back(p);
      }
      if (points.empty()) throw std::runtime_error("Scan has no finite points");
      problem.clouds.push_back(uni_ba::downsample(points, c.downsample));
    }
    RCLCPP_INFO(node->get_logger(), "algorithm=%s frames=%zu odometry=%zu loops=%zu lidar=%s",
                algorithm.c_str(), problem.poses.size(), c.odometry ? odometry : 0,
                c.loop ? loops : 0, c.lidar ? "enabled" : "disabled");
    // 纯位姿图直接调用统一求解器，启用 LiDAR 时按算法类型选择分层流程。
    const auto result = algorithm == "hba" && c.lidar ? uni_ba::HBA(c).optimize(problem) : uni_ba::BALM(c).optimize(problem);
    // 求解完成后创建独立输出目录，Session 导出器在成功时移除未完成标记。
    uni_ba::writePreview(c.preview_poses, result);
    const auto result_dir = ba_session::new_output(input, output, "uni_ba_" + algorithm);
    ba_session::Poses poses;
    for (const auto& pose : result) poses.push_back(pose.matrix());
    if (!graph_path.empty()) std::filesystem::copy_file(graph_path, result_dir / "graph.txt");
    // 保存实际生效的参数，以便复现实验中的因子权重和分层配置。
    std::ofstream settings;
    settings.exceptions(std::ios::badbit | std::ios::failbit);
    settings.open(result_dir / "resolved.yaml");
    settings << "uni_ba:\n  ros__parameters:\n";
    for (const auto& name : node->list_parameters({}, 100).names) {
      const auto parameter = node->get_parameter(name);
      settings << "    " << name << ": ";
      if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
        settings << std::quoted(parameter.as_string());
      else
        settings << parameter.value_to_string();
      settings << '\n';
    }
    settings.close();
    // 导出器将首帧对齐输入基准，并逐帧读取原始扫描生成全分辨率地图。
    ba_session::finish(input, poses, result_dir, save_map);
    RCLCPP_INFO(node->get_logger(), "Saved %s", result_dir.c_str());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
