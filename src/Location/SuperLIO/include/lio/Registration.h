#pragma once
// Reference-map registration types and selectable coarse registration.
// Fine registration is provided by the independent rpgo library.
#include "rpgo/core/Registration.hpp"
namespace super_lio_slam {
using rpgo::refineRegister;
using rpgo::registerSubmaps;
using rpgo::RegistrationCloud;
using rpgo::RegistrationResult;
using rpgo::RegistrationSettings;
using rpgo::validRigidTransform;
RegistrationResult coarseRegister(const RegistrationCloud::ConstPtr &source,
                                  const RegistrationCloud::ConstPtr &target,
                                  const RegistrationSettings &settings,
                                  const Eigen::Matrix4d *pose_hint = nullptr);
} // namespace super_lio_slam
