#include "rpgo/core/LoopRegistration.hpp"
#include "rpgo/core/CoarseRegistration.hpp"
#include <cmath>
#include <utility>
namespace rpgo {
RegistrationResult registerLoopCandidate(const RegistrationCloud::ConstPtr &source,
                                         const RegistrationCloud::ConstPtr &target,
                                         const RegistrationCloud::ConstPtr &current,
                                         const RegistrationSettings &s, const Eigen::Matrix4d &odom,
                                         double yaw, bool solid, const Eigen::Isometry3d &ext,
                                         const LoopRegistrationCallbacks &callbacks) {
  const auto method = coarseRegistrationMethod(s);
  const auto align_coarse = [&] {
    auto coarse = makeCoarseRegistration(s)->align(source, target, s);
    if (callbacks.coarse)
      callbacks.coarse(method, coarse);
    return coarse;
  };
  const auto refine_coarse = [&](RegistrationResult coarse) {
    const auto seed = coarse.transform;
    auto result = refineRegister(source, target, current, s, std::move(coarse));
    if (callbacks.fine)
      callbacks.fine(method, seed, result);
    return result;
  };
  if (method == "teaserpp") {
    auto coarse = align_coarse();
    if (coarse.accepted)
      return refine_coarse(std::move(coarse));
    return coarse;
  }

  const Eigen::Isometry3d local(ext.inverse() * Eigen::Isometry3d(odom) * ext);
  const auto with_yaw = [&](double angle) {
    auto guess = local;
    const double original = std::atan2(local.linear()(1, 0), local.linear()(0, 0));
    guess.linear() =
        (Eigen::AngleAxisd(angle - original, Eigen::Vector3d::UnitZ()) * local.linear()).eval();
    return (ext * guess * ext.inverse()).matrix().eval();
  };
  auto initial_pose = with_yaw(yaw);
  const char *initial = solid ? "solid_yaw" : "sc_yaw";
  auto result = registerSubmaps(source, target, current, s, initial_pose);
  if (solid && !result.accepted && result.reason != "few_gicp_points") {
    const auto reversed = with_yaw(-yaw);
    if ((reversed - initial_pose).norm() > 1e-6) {
      initial = "solid_reverse_yaw";
      initial_pose = reversed;
      result = registerSubmaps(source, target, current, s, initial_pose);
    }
  }
  if (!result.accepted && (initial_pose - odom).norm() > 1e-6 &&
      result.reason != "few_gicp_points") {
    initial = "odom";
    initial_pose = odom;
    result = registerSubmaps(source, target, current, s, initial_pose);
  }
  if (callbacks.fine)
    callbacks.fine(initial, initial_pose, result);
  if (method == "kiss_matcher" && !result.accepted && result.reason != "few_gicp_points") {
    auto coarse = align_coarse();
    if (coarse.accepted)
      return refine_coarse(std::move(coarse));
  }
  return result;
}
} // namespace rpgo
