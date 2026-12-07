#include "rpgo/core/CoarseRegistration.hpp"
#include <stdexcept>

namespace rpgo {

std::string_view coarseRegistrationMethod(const RegistrationSettings &settings) {
  if (!settings.coarse_registration_method.empty())
    return settings.coarse_registration_method;
  return settings.enable_teaserpp ? "teaserpp" : "none";
}

std::unique_ptr<CoarseRegistration> makeCoarseRegistration(const RegistrationSettings &settings) {
  const auto method = coarseRegistrationMethod(settings);
  if (method == "none")
    return nullptr;
  if (method == "teaserpp")
    return std::make_unique<TeaserCoarseRegistration>();
  if (method == "kiss_matcher")
    return std::make_unique<KissMatcherCoarseRegistration>();
  throw std::invalid_argument("coarse_registration_method must be none, teaserpp or kiss_matcher");
}

} // namespace rpgo
