#ifndef HBA_ROS2_UTILS_HPP
#define HBA_ROS2_UTILS_HPP

#include <chrono>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>

namespace hba_ros
{
// Shared only by optional BA debug publishers; initialized before worker creation.
inline rclcpp::Node::SharedPtr& node()
{
  static rclcpp::Node::SharedPtr instance;
  return instance;
}

inline double steady_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline bool data_directory(std::string& path, const rclcpp::Logger& logger)
{
  if (path.empty() || !std::filesystem::is_directory(path) ||
      !std::filesystem::is_regular_file(std::filesystem::path(path) / "pose.json") ||
      !std::filesystem::is_directory(std::filesystem::path(path) / "pcd")) {
    RCLCPP_ERROR(logger, "Set a dataset directory containing pose.json and pcd/: '%s'", path.c_str());
    return false;
  }
  if (path.back() != '/') path += '/';
  return true;
}
}
#endif
