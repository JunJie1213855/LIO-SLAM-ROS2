#ifndef BALM_ROS2_UTILS_HPP
#define BALM_ROS2_UTILS_HPP

#include <chrono>
#include <iostream>
#include <functional>
#include <stdexcept>
#include <thread>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace balm_ros
{
using CloudPublisher = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
inline rclcpp::Node::SharedPtr& node()
{
  static rclcpp::Node::SharedPtr instance;
  return instance;
}
inline bool& interactive()
{
  static bool enabled = false;
  return enabled;
}
inline rclcpp::Node::SharedPtr initialize(int argc, char** argv, const char* name)
{
  rclcpp::init(argc, argv);
  node() = std::make_shared<rclcpp::Node>(name);
  interactive() = node()->declare_parameter("interactive", false);
  node()->declare_parameter("keep_alive", true);
  return node();
}
inline rclcpp::QoS map_qos()
{
  // Retain scan chunks for RViz instances connecting after computation starts.
  return rclcpp::QoS(rclcpp::KeepLast(200)).reliable().transient_local();
}
inline std::string package_path()
{
  return ament_index_cpp::get_package_share_directory("balm2");
}
inline double steady_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline void require(bool condition, const std::string& message)
{
  if (!condition) throw std::runtime_error(message);
}
class Cancelled : public std::exception {};

class Session
{
  rclcpp::Node::SharedPtr& local_node_;
  std::function<void()> cleanup_;
public:
  Session(rclcpp::Node::SharedPtr& local_node, std::function<void()> cleanup)
    : local_node_(local_node), cleanup_(std::move(cleanup)) {}
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;
  ~Session()
  {
    // Release global publishers before the node/context and RMW shared library.
    cleanup_();
    node().reset();
    local_node_.reset();
    rclcpp::shutdown();
  }
};
inline Session session(rclcpp::Node::SharedPtr& n, std::function<void()> cleanup)
{
  return Session(n, std::move(cleanup));
}
inline bool proceed()
{
  if (!interactive()) return rclcpp::ok();
  int answer = 0;
  return static_cast<bool>(std::cin >> answer) && answer == 1;
}
inline void wait_for_input()
{
  if (!proceed()) throw Cancelled();
}
inline void preview_pause(double seconds)
{
  if (interactive()) std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}
inline int finish()
{
  RCLCPP_INFO(node()->get_logger(), "Experiment complete");
  if (node()->get_parameter("keep_alive").as_bool() && rclcpp::ok()) rclcpp::spin(node());
  return 0;
}
}
#endif
