#pragma once
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <type_traits>

namespace lamm {
// ROS 2 stores real-valued parameters as doubles, including algorithm floats.
template <typename T>
void param(const rclcpp::Node::SharedPtr &node, const std::string &name,
           T &value, const T &fallback) {
  using Storage = std::conditional_t<std::is_floating_point_v<T>, double,
      std::conditional_t<std::is_integral_v<T> && !std::is_same_v<T, bool>, int64_t, T>>;
  if (!node->has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = std::is_floating_point_v<T>;
    node->declare_parameter(name, rclcpp::ParameterValue(static_cast<Storage>(fallback)), descriptor);
  }
  const auto parameter = node->get_parameter(name);
  if constexpr (std::is_floating_point_v<T>) {
    value = static_cast<T>(parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
        ? static_cast<double>(parameter.as_int()) : parameter.as_double());
  } else {
    value = static_cast<T>(parameter.get_value<Storage>());
  }
}
inline builtin_interfaces::msg::Time stamp(double seconds) {
  return rclcpp::Time(static_cast<int64_t>(std::llround(seconds * 1e9)), RCL_ROS_TIME);
}
inline void require_file(const std::string &path) {
  if (!std::filesystem::is_regular_file(path))
    throw std::runtime_error("Required input file does not exist: " + path);
}
inline void directory(std::string &path) {
  if (path.empty() || !std::filesystem::is_directory(path))
    throw std::runtime_error("Set an existing dataset directory: " + path);
  if (path.back() != '/') path += '/';
}
inline void output_directory(std::string &path) {
  if (path.empty()) throw std::runtime_error("Output directory must not be empty");
  std::filesystem::create_directories(path);
  if (path.back() != '/') path += '/';
}
}  // namespace lamm
