#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

// All callbacks share one executor: a tree publication is an atomic snapshot.
// No TF lookup is used for ray origins. Scan endpoints and origins use the same
// synchronized pose, including when historical RPGO poses change after a loop.
class NavMapOctomap : public rclcpp::Node {
  using Pose = Eigen::Isometry3d;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Odom = nav_msgs::msg::Odometry;
  using Stamp = int64_t;

  struct Scan {
    octomap::Pointcloud body_points;
    Pose odom_pose;
  };

public:
  NavMapOctomap() : Node("navmap_octomap") {
    source_ = declare_parameter<std::string>("pose_source", "odometry");
    coordinates_ = declare_parameter<std::string>("cloud_coordinates", "odom");
    map_frame_ = declare_parameter<std::string>("map_frame", "world");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "world");
    body_frame_ = declare_parameter<std::string>("body_frame", "imu");
    sensor_frame_ = declare_parameter<std::string>("sensor_frame", "rslidar");
    resolution_ = declare_parameter("resolution", 0.2);
    min_range_ = declare_parameter("min_range", 1.0);
    max_range_ = declare_parameter("max_range", 20.0);
    sync_tolerance_ = declare_parameter("sync_tolerance_s", 0.05);
    capacity_ = declare_parameter("sync_queue_size", 200);
    max_keyframes_ = declare_parameter("max_keyframes", 10000);
    point_stride_ = declare_parameter("point_stride", 1);
    const double rate = declare_parameter("publish_rate_hz", 1.0);
    hit_ = declare_parameter("sensor_model.hit", 0.7);
    miss_ = declare_parameter("sensor_model.miss", 0.4);
    clamp_min_ = declare_parameter("sensor_model.min", 0.12);
    clamp_max_ = declare_parameter("sensor_model.max", 0.97);
    const auto extrinsic = declare_parameter<std::vector<double>>(
        "body_from_sensor", {0., 0., 0., 0., 0., 0.});
    if ((source_ != "odometry" && source_ != "optimized_path") ||
        (coordinates_ != "odom" && coordinates_ != "body" && coordinates_ != "sensor"))
      throw std::invalid_argument("Invalid pose_source or cloud_coordinates");
    if (!std::isfinite(resolution_) || resolution_ <= 0 || !std::isfinite(rate) || rate <= 0 ||
        !std::isfinite(min_range_) || min_range_ < 0 || !std::isfinite(max_range_) ||
        max_range_ <= min_range_ || !std::isfinite(sync_tolerance_) || sync_tolerance_ <= 0 ||
        capacity_ < 2 || max_keyframes_ < 1 || point_stride_ < 1 ||
        !(hit_ > 0.5 && hit_ < 1) || !(miss_ > 0 && miss_ < 0.5) ||
        !(clamp_min_ > 0 && clamp_min_ < 0.5) || !(clamp_max_ > 0.5 && clamp_max_ < 1) ||
        extrinsic.size() != 6 ||
        !std::all_of(extrinsic.begin(), extrinsic.end(), [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument("Invalid OctoMap, synchronization or extrinsic parameters");
    if (source_ == "odometry" && map_frame_ != odom_frame_)
      throw std::invalid_argument("odometry mode requires map_frame == odom_frame");
    body_from_sensor_ = Pose::Identity();
    body_from_sensor_.translation() = Eigen::Vector3d(extrinsic[0], extrinsic[1], extrinsic[2]);
    const double rad = std::acos(-1.0) / 180.0;
    body_from_sensor_.linear() =
        (Eigen::AngleAxisd(extrinsic[5] * rad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(extrinsic[4] * rad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(extrinsic[3] * rad, Eigen::Vector3d::UnitX())).toRotationMatrix();
    resetTree();
    pub_ = create_publisher<octomap_msgs::msg::Octomap>(
        declare_parameter<std::string>("octomap_topic", "/navmap/octomap_binary"),
        rclcpp::QoS(1).reliable().transient_local());
    auto input_qos = rclcpp::QoS(capacity_);
    if (!declare_parameter("subscriber_qos_reliable", true)) input_qos.best_effort();
    odom_sub_ = create_subscription<Odom>(
        declare_parameter<std::string>("odom_topic", "/lio/odom"), input_qos,
        [this](Odom::ConstSharedPtr msg) {
          try {
            if (msg->header.frame_id != odom_frame_ || msg->child_frame_id != body_frame_)
              throw std::invalid_argument("Odometry frame IDs differ from configured frames");
            pose(msg->pose.pose);
            if (!odoms_.empty() && stamp(msg->header.stamp) <= stamp(odoms_.back()->header.stamp))
              return;
            odoms_.push_back(msg);
            while (odoms_.size() > static_cast<size_t>(capacity_)) odoms_.pop_front();
            synchronize();
          } catch (const std::exception &e) { warn(e.what()); }
        });
    cloud_sub_ = create_subscription<Cloud>(
        declare_parameter<std::string>("cloud_topic", "/lio/cloud_world"), input_qos,
        [this](Cloud::ConstSharedPtr msg) {
          const auto &expected = coordinates_ == "odom" ? odom_frame_ :
                                  coordinates_ == "body" ? body_frame_ : sensor_frame_;
          if (msg->header.frame_id != expected) { warn("Cloud frame differs from cloud_coordinates"); return; }
          if (stamp(msg->header.stamp) <= last_scan_stamp_) return;
          clouds_.push_back(msg);
          while (clouds_.size() > static_cast<size_t>(capacity_)) {
            warn("Cloud sync queue full; dropping unmatched scan"); clouds_.pop_front();
          }
          synchronize();
        });
    if (source_ == "optimized_path") {
      path_sub_ = create_subscription<nav_msgs::msg::Path>(
          declare_parameter<std::string>("optimized_path_topic", "/lio_slam/path"),
          rclcpp::QoS(1).reliable().transient_local(),
          [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
            try {
              if (msg->header.frame_id != map_frame_ || msg->poses.empty())
                throw std::invalid_argument("Optimized path must be nonempty and in map_frame");
              if (msg->poses.size() > static_cast<size_t>(max_keyframes_))
                throw std::invalid_argument("Optimized path exceeds max_keyframes");
              std::map<Stamp, Pose> next;
              Stamp previous = -1;
              for (const auto &p : msg->poses) {
                const auto t = stamp(p.header.stamp);
                if (p.header.frame_id != map_frame_ || t <= previous)
                  throw std::invalid_argument("Path poses need matching frames and increasing scan timestamps");
                next.emplace(t, pose(p.pose)); previous = t;
              }
              path_ = std::move(next);
              dirty_ = true;
            } catch (const std::exception &e) { warn(e.what()); }
          });
    }
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { publish(); });
    RCLCPP_INFO(get_logger(), "NavMap: %s, %s clouds, output frame %s, resolution %.2f m",
                source_.c_str(), coordinates_.c_str(), map_frame_.c_str(), resolution_);
  }

private:
  static Stamp stamp(const builtin_interfaces::msg::Time &t) {
    return static_cast<Stamp>(t.sec) * 1000000000LL + t.nanosec;
  }
  static Pose pose(const geometry_msgs::msg::Pose &p) {
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    Eigen::Vector3d t(p.position.x, p.position.y, p.position.z);
    if (!q.coeffs().allFinite() || q.norm() < 1e-6 || !t.allFinite())
      throw std::invalid_argument("Nonfinite pose or invalid quaternion");
    Pose result = Pose::Identity();
    result.linear() = q.normalized().toRotationMatrix(); result.translation() = t;
    return result;
  }
  void warn(const char *message) {
    RCLCPP_WARN_THROTTLE(get_logger(), diagnostics_clock_, 5000, "%s", message);
  }
  void resetTree() {
    tree_ = std::make_unique<octomap::OcTree>(resolution_);
    tree_->setProbHit(hit_); tree_->setProbMiss(miss_);
    tree_->setClampingThresMin(clamp_min_); tree_->setClampingThresMax(clamp_max_);
    integrated_.clear();
  }
  Scan localScan(const Cloud &cloud, const Pose &odom_from_body) {
    for (const auto *name : {"x", "y", "z"}) {
      const auto f = std::find_if(cloud.fields.begin(), cloud.fields.end(),
          [name](const auto &field) { return field.name == name; });
      if (f == cloud.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32)
        throw std::invalid_argument("Cloud must contain FLOAT32 x/y/z fields");
    }
    if (cloud.is_bigendian || cloud.row_step != cloud.width * cloud.point_step ||
        cloud.data.size() != static_cast<size_t>(cloud.height) * cloud.row_step)
      throw std::invalid_argument("Expected packed little-endian PointCloud2");
    const Pose body_from_cloud = coordinates_ == "odom" ? odom_from_body.inverse() :
                                    coordinates_ == "sensor" ? body_from_sensor_ : Pose::Identity();
    Scan result; result.odom_pose = odom_from_body;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    size_t index = 0;
    for (; x != x.end(); ++x, ++y, ++z, ++index) {
      if (index % point_stride_ != 0) continue;
      Eigen::Vector3d p(*x, *y, *z);
      if (!p.allFinite()) continue;
      p = body_from_cloud * p;
      if ((p - body_from_sensor_.translation()).norm() < min_range_) continue;
      result.body_points.push_back(p.x(), p.y(), p.z());
    }
    return result;
  }
  void synchronize() {
    while (!clouds_.empty() && !odoms_.empty()) {
      const auto cloud = clouds_.front(); const Stamp t = stamp(cloud->header.stamp);
      auto hi = std::lower_bound(odoms_.begin(), odoms_.end(), t,
          [](const auto &o, Stamp time) { return stamp(o->header.stamp) < time; });
      if (hi == odoms_.end()) return;
      Pose transform;
      if (stamp((*hi)->header.stamp) == t) transform = pose((*hi)->pose.pose);
      else {
        if (hi == odoms_.begin()) { warn("Scan predates retained odometry"); clouds_.pop_front(); continue; }
        const auto lo = std::prev(hi);
        const Stamp lower = stamp((*lo)->header.stamp), upper = stamp((*hi)->header.stamp);
        if ((t - lower) * 1e-9 > sync_tolerance_ || (upper - t) * 1e-9 > sync_tolerance_) {
          warn("Odometry bracket exceeds sync_tolerance_s"); clouds_.pop_front(); continue;
        }
        const auto a = pose((*lo)->pose.pose), b = pose((*hi)->pose.pose);
        const double alpha = static_cast<double>(t - lower) / (upper - lower);
        transform = Pose::Identity();
        transform.translation() = (1 - alpha) * a.translation() + alpha * b.translation();
        transform.linear() = Eigen::Quaterniond(a.rotation()).slerp(alpha, Eigen::Quaterniond(b.rotation())).toRotationMatrix();
      }
      clouds_.pop_front();
      try {
        auto scan = localScan(*cloud, transform);
        if (scan.body_points.size() == 0) continue;
        if (source_ == "odometry") insert(scan, transform);
        else { scans_.insert_or_assign(t, std::move(scan)); pruneScans(); }
        last_scan_stamp_ = t; dirty_ = true;
      } catch (const std::exception &e) { warn(e.what()); }
    }
  }
  void pruneScans() {
    // Retain every current keyframe and a bounded queue of newer scans waiting
    // for RPGO's next path. Non-keyframes do not accumulate for the whole bag.
    int pending = 0;
    std::vector<Stamp> discard;
    for (auto it = scans_.rbegin(); it != scans_.rend(); ++it) {
      const Stamp t = it->first;
      if (path_.count(t)) continue;
      if ((!path_.empty() && t <= path_.rbegin()->first) || ++pending > capacity_)
        discard.push_back(t);
    }
    for (const auto t : discard) scans_.erase(t);
  }
  void insert(const Scan &scan, const Pose &map_from_body) {
    octomap::Pointcloud endpoints;
    endpoints.reserve(scan.body_points.size());
    for (const auto &p : scan.body_points) {
      const Eigen::Vector3d q = map_from_body * Eigen::Vector3d(p.x(), p.y(), p.z());
      endpoints.push_back(q.x(), q.y(), q.z());
    }
    const Eigen::Vector3d origin = map_from_body * body_from_sensor_.translation();
    tree_->insertPointCloud(endpoints, octomap::point3d(origin.x(), origin.y(), origin.z()),
                            max_range_, true, true);
  }
  void publish() {
    if (!dirty_) return;
    Stamp latest = last_scan_stamp_;
    bool rebuild = false;
    if (source_ == "optimized_path") {
      if (path_.empty()) return;
      for (const auto &[t, p] : path_) {
        (void)p;
        if (!scans_.count(t)) {
          warn("Missing a path keyframe scan; start NavMap before bag playback. Not publishing an incomplete map.");
          return;
        }
      }
      for (const auto &[t, p] : integrated_) {
        auto current = path_.find(t);
        if (current == path_.end() || !current->second.matrix().isApprox(p.matrix(), 1e-8)) {
          rebuild = true; break;
        }
      }
      if (rebuild) resetTree();
      for (const auto &[t, p] : path_) {
        if (!integrated_.count(t)) { insert(scans_.at(t), p); integrated_.emplace(t, p); }
      }
      latest = path_.rbegin()->first;
      pruneScans();
    }
    tree_->updateInnerOccupancy(); tree_->prune();
    octomap_msgs::msg::Octomap msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = rclcpp::Time(latest);
    if (!octomap_msgs::binaryMapToMsg(*tree_, msg)) { warn("OctoMap serialization failed"); return; }
    pub_->publish(msg); dirty_ = false;
    RCLCPP_INFO(get_logger(), "Published OctoMap: %zu nodes, %zu optimized keyframes%s",
                tree_->size(), integrated_.size(), rebuild ? " (rebuilt after pose correction)" : "");
  }

  std::string source_, coordinates_, map_frame_, odom_frame_, body_frame_, sensor_frame_;
  double resolution_, min_range_, max_range_, sync_tolerance_, hit_, miss_, clamp_min_, clamp_max_;
  int capacity_, max_keyframes_, point_stride_;
  Pose body_from_sensor_;
  bool dirty_ = false;
  Stamp last_scan_stamp_ = -1;
  std::unique_ptr<octomap::OcTree> tree_;
  std::deque<Odom::ConstSharedPtr> odoms_;
  std::deque<Cloud::ConstSharedPtr> clouds_;
  std::map<Stamp, Scan> scans_;
  std::map<Stamp, Pose> path_, integrated_;
  rclcpp::Clock diagnostics_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr pub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<NavMapOctomap>()); }
  catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("navmap_octomap"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
