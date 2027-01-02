#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <set>

#include "ada_hba.h"
#include "hba.h"
#include "session_input.hpp"

namespace {
/*
 * @brief 以最终世界坐标导出各层彩色区域及原始帧归属、边指标和父子关系。
 */
void exportHierarchy(const uni_ba::HierarchyTrace& trace,
                     const uni_ba::Problem& problem, const uni_ba::Poses& poses,
                     const Eigen::Matrix4d& alignment,
                     const std::filesystem::path& output, double resolution,
                     std::shared_ptr<uni_ba::Profiler> profiler) {
  if (trace.regions.empty()) return;
  const auto directory = output / "hierarchy";
  std::filesystem::create_directories(directory);
  std::ofstream manifest(directory / "regions.json");
  manifest.exceptions(std::ios::badbit | std::ios::failbit);
  manifest << "{\"coordinate_frame\":\"map\",\"pose_state\":\"final\","
              "\"regions\":[\n";
  std::ofstream assignments(directory / "frame_regions.csv");
  assignments.exceptions(std::ios::badbit | std::ios::failbit);
  assignments << "level,region,original_frame\n";
  for (size_t id = 0; id < trace.regions.size(); ++id) {
    const auto& region = trace.regions[id];
    uni_ba::Stage region_stage(
        profiler,
        "export.L" + std::to_string(region.level) + ".R" + std::to_string(id),
        region.frames.size());
    const auto level = directory / ("level_" + std::to_string(region.level));
    std::filesystem::create_directories(level);
    uni_ba::Cloud cloud;
    for (auto frame : region.frames) {
      if (frame >= problem.clouds.size())
        throw std::runtime_error("Invalid hierarchy original frame index");
      assignments << region.level << ',' << id << ',' << frame << '\n';
      const gtsam::Pose3 pose(alignment * poses[frame].matrix());
      for (const auto& point : problem.clouds[frame])
        cloud.push_back(pose.transformFrom(point));
    }
    if (profiler)
      profiler->record("inventory", "export.raw_points", 0.,
                       region.frames.size(), cloud.size());
    cloud = uni_ba::downsample(cloud, resolution);
    // 不同层采用不同色系，同层区域使用明度变化，支持叠加检查层次。
    const std::array<std::array<int, 3>, 6> palette{{{{230, 90, 65}},
                                                     {{55, 180, 110}},
                                                     {{65, 125, 235}},
                                                     {{195, 90, 220}},
                                                     {{235, 180, 45}},
                                                     {{50, 190, 205}}}};
    const auto level_color = palette[region.level % palette.size()];
    const double brightness = .60 + .40 * double((id * 37) % 101) / 100.;
    const uint32_t color = (uint32_t(level_color[0] * brightness) << 16) |
                           (uint32_t(level_color[1] * brightness) << 8) |
                           uint32_t(level_color[2] * brightness);
    Eigen::Vector3d low =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d high = -low;
    const auto name = "level_" + std::to_string(region.level) + "/region_" +
                      std::to_string(id) + ".pcd";
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(directory / name, std::ios::binary);
    file << "VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 "
            "1 1 1\nWIDTH "
         << cloud.size() << "\nHEIGHT 1\nPOINTS " << cloud.size()
         << "\nDATA binary\n";
    for (const auto& point : cloud) {
      const float xyz[] = {float(point.x()), float(point.y()),
                           float(point.z())};
      file.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
      file.write(reinterpret_cast<const char*>(&color), sizeof(color));
      low = low.cwiseMin(point);
      high = high.cwiseMax(point);
    }
    int parent = -1;
    const std::set<size_t> current(region.frames.begin(), region.frames.end());
    for (size_t other = 0; other < trace.regions.size(); ++other) {
      if (trace.regions[other].level != region.level + 1) continue;
      const std::set<size_t> candidate(trace.regions[other].frames.begin(),
                                       trace.regions[other].frames.end());
      if (std::includes(candidate.begin(), candidate.end(), current.begin(),
                        current.end())) {
        parent = other;
        break;
      }
    }
    if (id) manifest << ",\n";
    manifest << "{\"id\":" << id << ",\"level\":" << region.level
             << ",\"parent\":" << parent << ",\"cloud\":\"" << name
             << "\",\"color_rgb\":[" << ((color >> 16) & 255) << ','
             << ((color >> 8) & 255) << ',' << (color & 255)
             << "],\"level_color_rgb\":[" << level_color[0] << ','
             << level_color[1] << ',' << level_color[2] << "],\"bounds\":[";
    for (int axis = 0; axis < 3; ++axis) {
      if (axis) manifest << ',';
      manifest << low[axis];
    }
    for (int axis = 0; axis < 3; ++axis) manifest << ',' << high[axis];
    manifest << "],\"frames\":[";
    for (size_t k = 0; k < region.frames.size(); ++k) {
      if (k) manifest << ',';
      manifest << region.frames[k];
    }
    manifest << "]}";
  }
  manifest << "\n]}\n";
  std::ofstream metrics(directory / "geometry_edges.csv");
  metrics.exceptions(std::ios::badbit | std::ios::failbit);
  metrics << "level,from,to,divergence,support,effective_rank,weight\n";
  for (const auto& row : trace.metrics) metrics << row << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("uni_ba");
  const auto started = std::chrono::steady_clock::now();
  auto elapsed = [&]() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         started)
        .count();
  };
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
    c.odometry =
        node->declare_parameter("factors.odometry_enabled", c.odometry);
    c.loop = node->declare_parameter("factors.loop_enabled", c.loop);
    c.lidar = node->declare_parameter("factors.lidar_ba_enabled", c.lidar);
    c.lidar_sigma =
        node->declare_parameter("factors.lidar_sigma", c.lidar_sigma);
    c.loop_huber = node->declare_parameter("factors.loop_huber", c.loop_huber);
    c.lidar_huber =
        node->declare_parameter("factors.lidar_huber", c.lidar_huber);
    c.prior_rotation_sigma = node->declare_parameter(
        "factors.prior_rotation_sigma", c.prior_rotation_sigma);
    c.prior_translation_sigma = node->declare_parameter(
        "factors.prior_translation_sigma", c.prior_translation_sigma);
    c.weight_mode =
        node->declare_parameter("factors.lidar_weight_mode", c.weight_mode);
    c.map.voxel_size =
        node->declare_parameter("voxelmap.voxel_size", c.map.voxel_size);
    c.map.max_depth =
        node->declare_parameter("voxelmap.max_depth", c.map.max_depth);
    c.map.min_points =
        node->declare_parameter("voxelmap.min_points", c.map.min_points);
    c.map.min_frames =
        node->declare_parameter("voxelmap.min_frames", c.map.min_frames);
    c.map.eigen_ratio =
        node->declare_parameter("voxelmap.eigen_ratio", c.map.eigen_ratio);
    c.map.min_eigen_gap =
        node->declare_parameter("voxelmap.min_eigen_gap", c.map.min_eigen_gap);
    c.outer_iterations = node->declare_parameter("solver.max_outer_iterations",
                                                 c.outer_iterations);
    c.lm_iterations =
        node->declare_parameter("solver.max_lm_iterations", c.lm_iterations);
    c.relative_tolerance = node->declare_parameter(
        "solver.relative_cost_tolerance", c.relative_tolerance);
    c.downsample = node->declare_parameter("downsample_size", c.downsample);
    c.levels = node->declare_parameter("hba.levels", c.levels);
    c.window_size = node->declare_parameter("hba.window_size", c.window_size);
    c.stride = node->declare_parameter("hba.stride", c.stride);
    c.threads = node->declare_parameter("hba.threads", c.threads);
    c.final_global_ba =
        node->declare_parameter("hba.final_global_ba", c.final_global_ba);
    c.merged_downsample = node->declare_parameter("hba.merged_downsample_size",
                                                  c.merged_downsample);
    const bool export_regions = node->declare_parameter("export_submaps", true);
    const double export_resolution =
        node->declare_parameter("submap_export_resolution", .3);
    if (!std::isfinite(export_resolution) || export_resolution < 0.)
      throw std::runtime_error(
          "submap_export_resolution must be finite and nonnegative");
    const auto profile_csv =
        node->declare_parameter("profile_csv", std::string(""));
    if (!profile_csv.empty())
      c.profiler = std::make_shared<uni_ba::Profiler>(profile_csv);
    c.ada_cache_frames =
        node->declare_parameter("ada.cache_frames", c.ada_cache_frames);
    c.ada_reconcile = node->declare_parameter("ada.reconcile", c.ada_reconcile);
    c.ada_information_cap =
        node->declare_parameter("ada.information_cap", c.ada_information_cap);
    c.ada_observability =
        node->declare_parameter("ada.observability", c.ada_observability);
    c.ada_translation_prior = node->declare_parameter("ada.translation_prior",
                                                      c.ada_translation_prior);
    c.ada_rotation_prior =
        node->declare_parameter("ada.rotation_prior", c.ada_rotation_prior);
    c.ada_radius = node->declare_parameter("ada.radius", c.ada_radius);
    c.ada_max_radius =
        node->declare_parameter("ada.max_radius", c.ada_max_radius);
    c.ada_drift = node->declare_parameter("ada.drift", c.ada_drift);
    c.ada_distance =
        node->declare_parameter("ada.match_distance", c.ada_distance);
    c.ada_divergence =
        node->declare_parameter("ada.max_divergence", c.ada_divergence);
    c.ada_support = node->declare_parameter("ada.min_support", c.ada_support);
    c.ada_length =
        node->declare_parameter("ada.reference_length", c.ada_length);
    c.ada_beta = node->declare_parameter("ada.rank_beta", c.ada_beta);
    c.ada_samples = node->declare_parameter("ada.samples", c.ada_samples);
    c.ada_neighbors = node->declare_parameter("ada.neighbors", c.ada_neighbors);
    c.ada_target = node->declare_parameter("ada.target_frames", c.ada_target);
    c.ada_max_frames =
        node->declare_parameter("ada.max_frames", c.ada_max_frames);
    c.ada_min_frames =
        node->declare_parameter("ada.min_frames", c.ada_min_frames);
    if (export_regions)
      c.hierarchy = std::make_shared<uni_ba::HierarchyTrace>();
    uni_ba::validate(c);
    if (algorithm != "balm" && algorithm != "hba" && algorithm != "ada_hba")
      throw std::runtime_error("algorithm must be balm, hba or ada_hba");
    if (session.empty()) throw std::runtime_error("session_dir is required");
    if (!c.prior)
      throw std::runtime_error("Enable prior to fix the global gauge");
    auto input_stage = std::make_unique<uni_ba::Stage>(c.profiler, "input");
    ba_session::Input input(session);
    uni_ba::Problem problem;
    // 请求测量约束且未指定图文件时，直接读取同一 Session 保存的原始测量。
    if (graph_path.empty() && (c.odometry || c.loop)) {
      const auto saved_graph = input.root / "posegraph.g2o";
      if (std::filesystem::is_regular_file(saved_graph)) {
        graph_path = saved_graph.string();
        node->set_parameter(rclcpp::Parameter("graph_file", graph_path));
        RCLCPP_INFO(node->get_logger(), "Using Session measurements: %s",
                    graph_path.c_str());
      }
    }
    problem.edges = uni_ba::readGraph(graph_path, input.poses.size());
    size_t odometry = 0, loops = 0;
    for (const auto& edge : problem.edges) {
      if (edge.loop)
        ++loops;
      else
        ++odometry;
    }
    // 因子开关开启时要求真实测量存在，避免误以为轨迹文件包含原始观测。
    if ((c.odometry && !odometry) || (c.loop && !loops))
      throw std::runtime_error(
          "Enabled odometry/loop factors require corresponding graph_file "
          "observations");
    // 优化点云保留在各自雷达坐标系，过滤非有限点后进行体素降采样。
    for (size_t i = 0; i < input.poses.size(); ++i) {
      problem.poses.emplace_back(input.poses[i]);
      pcl::PointCloud<pcl::PointXYZI> cloud;
      if (pcl::io::loadPCDFile(input.scans[i], cloud) != 0)
        throw std::runtime_error("Cannot load " + input.scans[i]);
      uni_ba::Cloud points;
      for (const auto& point : cloud) {
        Eigen::Vector3d p(point.x, point.y, point.z);
        if (p.allFinite()) points.push_back(p);
      }
      if (points.empty()) throw std::runtime_error("Scan has no finite points");
      problem.clouds.push_back(uni_ba::downsample(points, c.downsample));
    }
    RCLCPP_INFO(node->get_logger(),
                "algorithm=%s frames=%zu odometry=%zu loops=%zu lidar=%s",
                algorithm.c_str(), problem.poses.size(),
                c.odometry ? odometry : 0, c.loop ? loops : 0,
                c.lidar ? "enabled" : "disabled");
    // 纯位姿图直接调用统一求解器，启用 LiDAR 时按算法类型选择分层流程。
    input_stage.reset();
    if (c.profiler) {
      size_t capacity = 0;
      for (const auto& cloud : problem.clouds) capacity += cloud.capacity();
      c.profiler->record("inventory", "input.cloud_capacity", 0.,
                         problem.clouds.size(), capacity);
    }
    const double input_finished = elapsed();
    auto optimization_stage = std::make_unique<uni_ba::Stage>(
        c.profiler, "optimization", problem.poses.size());
    uni_ba::Poses result;
    if (algorithm == "ada_hba" && c.lidar)
      result = uni_ba::AdaHBA(c).optimize(problem);
    else if (algorithm == "hba" && c.lidar)
      result = uni_ba::HBA(c).optimize(problem);
    else
      result = uni_ba::BALM(c).optimize(problem);
    optimization_stage.reset();
    const double optimization_finished = elapsed();
    // 求解完成后创建独立输出目录，Session 导出器在成功时移除未完成标记。
    uni_ba::writePreview(c.preview_poses, result);
    const auto result_dir =
        ba_session::new_output(input, output, "uni_ba_" + algorithm);
    ba_session::Poses poses;
    for (const auto& pose : result) poses.push_back(pose.matrix());
    if (!graph_path.empty())
      std::filesystem::copy_file(graph_path, result_dir / "graph.txt");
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
    auto export_stage = std::make_unique<uni_ba::Stage>(
        c.profiler, "hierarchy_export", problem.poses.size());
    if (c.hierarchy)
      exportHierarchy(*c.hierarchy, problem, result,
                      input.poses.front() * result.front().matrix().inverse(),
                      result_dir, export_resolution, c.profiler);
    export_stage.reset();
    const double hierarchy_finished = elapsed();
    auto map_stage = std::make_unique<uni_ba::Stage>(c.profiler, "map_export",
                                                     problem.poses.size());
    ba_session::finish(input, poses, result_dir, save_map);
    map_stage.reset();
    const double map_finished = elapsed();
    std::ofstream performance(result_dir / "performance.json");
    performance.exceptions(std::ios::badbit | std::ios::failbit);
    performance << std::setprecision(12) << "{\"input_s\":" << input_finished
                << ",\"optimization_s\":"
                << optimization_finished - input_finished
                << ",\"hierarchy_export_s\":"
                << hierarchy_finished - optimization_finished
                << ",\"map_export_s\":" << map_finished - hierarchy_finished
                << ",\"total_s\":" << map_finished << "}\n";
    RCLCPP_INFO(node->get_logger(), "Saved %s", result_dir.c_str());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
