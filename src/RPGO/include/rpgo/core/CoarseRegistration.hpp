#pragma once

#include "rpgo/core/Registration.hpp"
#include <memory>
#include <string_view>

namespace rpgo {

class CoarseRegistration {
public:
  virtual ~CoarseRegistration() = default;

  // Estimate the rigid transform that maps source points into target coordinates.
  virtual RegistrationResult align(const RegistrationCloud::ConstPtr &source,
                                   const RegistrationCloud::ConstPtr &target,
                                   const RegistrationSettings &settings) const = 0;
};

class TeaserCoarseRegistration final : public CoarseRegistration {
public:
  RegistrationResult align(const RegistrationCloud::ConstPtr &source,
                           const RegistrationCloud::ConstPtr &target,
                           const RegistrationSettings &settings) const override;
};

class KissMatcherCoarseRegistration final : public CoarseRegistration {
public:
  RegistrationResult align(const RegistrationCloud::ConstPtr &source,
                           const RegistrationCloud::ConstPtr &target,
                           const RegistrationSettings &settings) const override;
};

std::string_view coarseRegistrationMethod(const RegistrationSettings &settings);
bool kissMatcherAvailable();
std::unique_ptr<CoarseRegistration> makeCoarseRegistration(const RegistrationSettings &settings);

} // namespace rpgo
