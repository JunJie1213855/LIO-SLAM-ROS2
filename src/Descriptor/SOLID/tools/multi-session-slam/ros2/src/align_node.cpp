// SOLiD multi-session alignment node (ROS 2).
//
// Loads sessions saved by any SOLiD front-end, aligns them to the first one with
// solid::backend::Aligner, saves the result and publishes it for RViz (latched):
//   solid_ms/paths, solid_ms/loops (MarkerArray), solid_ms/map (PointCloud2), transient local.
#include <algorithm>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "solid/backend/aligner.hpp"
#include "solid/backend/params_yaml.hpp"

namespace {

std::string base_name(std::string dir) {
  while (!dir.empty() && dir.back() == '/') dir.pop_back();
  return dir.substr(dir.find_last_of('/') + 1);
}

geometry_msgs::msg::Point to_point(const Eigen::Isometry3d& T) {
  geometry_msgs::msg::Point p;
  p.x = T.translation().x();
  p.y = T.translation().y();
  p.z = T.translation().z();
  return p;
}

// Bright session colors remain distinct against the black RViz background.
const float kColors[][3] = {{0.1f, 0.85f, 1.0f}, {1.0f, 0.75f, 0.15f}, {0.2f, 1.0f, 0.55f},
                            {0.95f, 0.35f, 0.95f}, {0.65f, 0.65f, 1.0f}};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("solid_multi_session");
  auto log = node->get_logger();
  int ret = 0;
  try {
    const std::string config = node->declare_parameter<std::string>("config", "");
    const std::string save_dir = node->declare_parameter<std::string>("save_dir", "");
    const std::string frame = node->declare_parameter<std::string>("frame_id", "map");
    const double map_voxel = node->declare_parameter<double>("map_voxel", 0.5);
    // `sessions`: one string of folders separated by spaces or commas (first = central).
    std::string joined = node->declare_parameter<std::string>("sessions", "");
    std::replace(joined.begin(), joined.end(), ',', ' ');
    std::vector<std::string> dirs;
    dirs = node->declare_parameter<std::vector<std::string>>("session_paths", std::vector<std::string>{});
    if (dirs.empty()) {
      std::istringstream ss(joined);
      for (std::string d; ss >> d;) dirs.push_back(d);
    }
    const bool exit_after_save = node->declare_parameter<bool>("exit_after_save", false);
    if (dirs.size() < 2) throw std::runtime_error("need at least two sessions (first = central)");
    const solid::backend::AlignParams params = solid::backend::load_params(config);

    std::vector<std::shared_ptr<solid::backend::Session>> sessions;
    for (const auto& d : dirs) {
      sessions.push_back(std::make_shared<solid::backend::Session>(d, base_name(d), params.scan_voxel));
      RCLCPP_INFO(log, "[solid_ms] session %s: %zu keyframes", sessions.back()->name().c_str(),
               sessions.back()->size());
    }

    const solid::backend::AlignResult r = solid::backend::Aligner(params).align(sessions);
    for (std::size_t s = 1; s < sessions.size(); ++s) {
      int cands = 0, verified = 0;
      for (const auto& l : r.loops)
        if (l.session == static_cast<int>(s)) cands++, verified += l.verified;
      RCLCPP_INFO(log, "[solid_ms] %s -> %s: %d SOLiD candidates, %d verified, %d inliers, %s",
               sessions[s]->name().c_str(), sessions[0]->name().c_str(), cands, verified,
               r.sessions[s].inliers, r.sessions[s].aligned ? "ALIGNED" : "not aligned");
    }
    RCLCPP_INFO(log, "[solid_ms] done in %.1f s", r.seconds);
    if (!save_dir.empty()) {
      if (!solid::backend::Aligner::save(save_dir, sessions, r))
        throw std::runtime_error("Cannot save SOLiD alignment");
      std::ofstream status(save_dir + "/alignment_status.txt");
      status.exceptions(std::ios::badbit | std::ios::failbit);
      for (const auto& result : r.sessions)
        status << result.aligned << ' ' << result.inliers << '\n';
      status.close();
      RCLCPP_INFO(log, "[solid_ms] saved to %s", save_dir.c_str());
    }
    if (exit_after_save) {
      rclcpp::shutdown();
      return 0;
    }

    // ---- RViz (latched) ----
    const auto latched = rclcpp::QoS(1).transient_local();
    auto pub_path = node->create_publisher<visualization_msgs::msg::MarkerArray>("solid_ms/paths", latched);
    auto pub_loops = node->create_publisher<visualization_msgs::msg::MarkerArray>("solid_ms/loops", latched);
    auto pub_map = node->create_publisher<sensor_msgs::msg::PointCloud2>("solid_ms/map", latched);
    const auto now = node->now();

    visualization_msgs::msg::MarkerArray paths;
    for (std::size_t s = 0; s < sessions.size(); ++s) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame;
      m.header.stamp = now;
      m.ns = sessions[s]->name();
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.04;
      const float* c = kColors[s % 5];
      m.color.r = c[0], m.color.g = c[1], m.color.b = c[2], m.color.a = 1.0f;
      for (const auto& T : r.sessions[s].poses) m.points.push_back(to_point(T));
      paths.markers.push_back(m);
    }
    pub_path->publish(paths);

    visualization_msgs::msg::MarkerArray loops;
    visualization_msgs::msg::Marker lines, vertices;
    lines.header.frame_id = vertices.header.frame_id = frame;
    lines.header.stamp = vertices.header.stamp = now;
    lines.ns = "inter_session_loops";
    vertices.ns = "inter_session_loop_vertices";
    lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    vertices.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    lines.pose.orientation.w = vertices.pose.orientation.w = 1.0;
    lines.scale.x = 0.03;
    vertices.scale.x = vertices.scale.y = vertices.scale.z = 0.25;
    lines.color.r = 1.0f, lines.color.g = 0.1f, lines.color.b = 0.1f, lines.color.a = 1.0f;
    vertices.color = lines.color;
    std::set<std::pair<std::size_t, std::size_t>> loop_vertices;
    for (const auto& l : r.loops) {
      if (!l.inlier) continue;
      lines.points.push_back(to_point(r.sessions[0].poses[l.central_kf]));
      lines.points.push_back(to_point(r.sessions[l.session].poses[l.query_kf]));
      loop_vertices.emplace(0, l.central_kf);
      loop_vertices.emplace(l.session, l.query_kf);
    }
    for (const auto& [session, keyframe] : loop_vertices)
      vertices.points.push_back(to_point(r.sessions[session].poses[keyframe]));
    lines.action = lines.points.empty() ? visualization_msgs::msg::Marker::DELETE
                                       : visualization_msgs::msg::Marker::ADD;
    vertices.action = vertices.points.empty() ? visualization_msgs::msg::Marker::DELETE
                                             : visualization_msgs::msg::Marker::ADD;
    loops.markers.push_back(lines);
    loops.markers.push_back(vertices);
    pub_loops->publish(loops);

    // Offline results have no live robot. Show each aligned session's first and
    // final recorded sensor pose with unique TF names, without replacing LIO TF.
    auto tf = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);
    std::vector<geometry_msgs::msg::TransformStamped> frames;
    for (std::size_t s = 0; s < r.sessions.size(); ++s) {
      const auto& result = r.sessions[s];
      if (!result.aligned || result.poses.empty()) continue;
      for (const bool end : {false, true}) {
        const auto& pose = end ? result.poses.back() : result.poses.front();
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = frame;
        transform.header.stamp = now;
        transform.child_frame_id = "solid_ms/session_" + std::to_string(s) + (end ? "_end" : "_start");
        transform.transform.translation.x = pose.translation().x();
        transform.transform.translation.y = pose.translation().y();
        transform.transform.translation.z = pose.translation().z();
        const Eigen::Quaterniond q(pose.rotation());
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();
        frames.push_back(transform);
      }
    }
    tf->sendTransform(frames);

    sensor_msgs::msg::PointCloud2 map;
    pcl::toROSMsg(*solid::backend::build_map(sessions, r, map_voxel), map);
    map.header.frame_id = frame;
    map.header.stamp = now;
    pub_map->publish(map);
    RCLCPP_INFO(log, "[solid_ms] published solid_ms/paths, loops, map (frame %s)", frame.c_str());
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(log, "[solid_ms] %s", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
