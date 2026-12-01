#include "rpgo/core/Registration.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>
#ifdef RPGO_HAS_CUDA
#include <cuda_runtime_api.h>
#endif

namespace rpgo {
DeviceInfo detectDevices() {
  DeviceInfo result;
  result.cpu_threads = std::max(1u, std::thread::hardware_concurrency());
#ifdef RPGO_HAS_CUDA
  result.cuda_compiled = true;
  const auto error = cudaGetDeviceCount(&result.cuda_device_count);
  if (error != cudaSuccess) {
    result.cuda_device_count = 0;
    result.cuda_status = cudaGetErrorString(error);
  } else
    result.cuda_status =
        result.cuda_device_count ? "available" : "no CUDA devices";
#else
  result.cuda_status = "not compiled; CPU-only build";
#endif
  return result;
}
void validateRegistrationSettings(const RegistrationSettings &s) {
  if (s.algorithm != "gicp" && s.algorithm != "gicp_st" &&
      s.algorithm != "vgicp" && s.algorithm != "ndt")
    throw std::invalid_argument(
        "registration_algorithm must be gicp, gicp_st, vgicp or ndt");
  if (s.device != "cpu" && s.device != "cuda" && s.device != "gpu")
    throw std::invalid_argument("registration_device must be cpu, cuda or gpu");
  const bool gpu = s.device != "cpu";
  if ((!gpu && s.algorithm == "ndt") ||
      (gpu && s.algorithm != "vgicp" && s.algorithm != "ndt"))
    throw std::invalid_argument(
        "Unsupported algorithm/device pair: " + s.algorithm + "/" + s.device);
  if (s.num_threads < 1 || s.covariance_neighbors < 4 || s.min_points < 3 ||
      s.max_iterations < 1 || s.min_inliers < 3 || s.max_source < 0 ||
      s.max_target < 0)
    throw std::invalid_argument(
        "Invalid registration point/iteration/thread limits");
  for (const double value :
       {s.voxel, s.voxel_resolution, s.transformation_epsilon,
        s.rotation_epsilon, s.correspondence_distance, s.quality_radius,
        s.max_mse, s.min_information_ratio, s.max_translation,
        s.max_rotation_deg})
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(
          "Registration scales/quality limits must be finite and positive");
  if (!std::isfinite(s.min_overlap) || !std::isfinite(s.min_current_overlap) ||
      s.min_overlap <= 0 || s.min_overlap >= 1 || s.min_current_overlap <= 0 ||
      s.min_current_overlap >= 1)
    throw std::invalid_argument(
        "Strict overlap limits must be between zero and one");
  if (gpu) {
    const auto info = detectDevices();
    if (!info.cuda_compiled)
      throw std::invalid_argument(
          "CUDA registration requested from a CPU-only RPGO build");
    if (!info.cuda_device_count)
      throw std::runtime_error(
          "CUDA registration requested but no GPU is available: " +
          info.cuda_status);
  }
}
} // namespace rpgo
