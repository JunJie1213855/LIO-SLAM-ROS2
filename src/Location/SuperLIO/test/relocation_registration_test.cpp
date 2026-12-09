#include "lio/Registration.h"
#include "lio/RelocationRegistration.h"
#include "rpgo/core/CoarseRegistration.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <random>
#include <stdexcept>

using namespace super_lio_slam;
void require(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
Eigen::Isometry3d pose(double yaw, double x, double y) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation() = Eigen::Vector3d(x, y, 0);
  return t;
}
RegistrationCloud::Ptr one(float x) {
  RegistrationCloud::Ptr cloud(new RegistrationCloud);
  pcl::PointXYZI p;
  p.x = x;
  p.y = 0;
  p.z = 0;
  cloud->push_back(p);
  return cloud;
}
int main() {
  try {
    RegistrationCloud::Ptr target(new RegistrationCloud);
    std::mt19937 rng(47);
    std::uniform_real_distribution<float> random(0, 1);
    for (int box = 0; box < 5; ++box)
      for (int face = 0; face < 6; ++face)
        for (int j = 0; j < 500; ++j) {
          pcl::PointXYZI p;
          Eigen::Vector3f low(box * 2.3f - 5, box % 2 * 3.1f - 3, 0),
              extent(1.5f + box * .2f, 2.1f, 1.0f + box * .4f);
          Eigen::Vector3f v = low + extent.cwiseProduct(Eigen::Vector3f(
                                        random(rng), random(rng), random(rng)));
          v[face / 2] = low[face / 2] + (face % 2) * extent[face / 2];
          p.getVector3fMap() = v;
          target->push_back(p);
        }
    const auto truth = pose(.35, .7, -.4);
    RegistrationCloud::Ptr source(new RegistrationCloud);
    pcl::transformPointCloud(*target, *source,
                             truth.inverse().matrix().cast<float>().eval());
    RegistrationSettings settings;
    settings.voxel = .3;
    settings.normal_radius = .8;
    settings.feature_radius = 1.6;
    settings.min_baseline = 1;
    settings.min_inliers = 50;
    settings.quality_radius = .6;
    settings.max_mse = .05;
    auto filtered = [&](const RegistrationCloud::Ptr &cloud) {
      RegistrationCloud::Ptr result(new RegistrationCloud);
      pcl::VoxelGrid<pcl::PointXYZI> grid;
      grid.setLeafSize(settings.voxel, settings.voxel, settings.voxel);
      grid.setInputCloud(cloud);
      grid.filter(*result);
      return result;
    };
    const auto src = filtered(source), dst = filtered(target);
    auto kiss_settings = settings;
    kiss_settings.coarse_registration_method = "kiss_matcher";
    kiss_settings.kiss_matcher_voxel = .3;
    if (rpgo::kissMatcherAvailable()) {
      for (const bool use_hint : {false, true}) {
        RelocationSnapshot task;
        task.local_map = source;
        task.current_cloud = source;
        task.reference = target;
        if (use_hint)
          task.world_from_local_hint = truth.matrix();
        const auto result = registerRelocation(task, kiss_settings, 0, 10);
        std::cout << "KISS relocation hint=" << use_hint << " reason="
                  << result.registration.reason << std::endl;
        require(result.registration.accepted, "KISS relocation rejected known transform");
        require((result.registration.transform - truth.matrix()).norm() < .12,
                "KISS relocation returned incorrect W<-S transform");
        require(result.registration.coarse_ms > 0 && result.registration.pairs > 0,
                "KISS coarse metrics were lost during fine registration");
      }
      require(!coarseRegister(one(0), one(0), kiss_settings).accepted,
              "KISS accepted sparse input");
    } else {
      require(coarseRegister(src, dst, kiss_settings).reason == "kiss_matcher_not_built",
              "Missing KISS library was not reported");
    }
#ifdef SUPERLIO_WITH_TEASER
    auto coarse = coarseRegister(src, dst, settings);
    std::cout << "coarse " << coarse.reason << " pairs=" << coarse.pairs
              << " inliers=" << coarse.coarse_inliers << "\n"
              << coarse.transform << std::endl;
    require(coarse.accepted, "TEASER known transform rejected");
    require(std::isfinite(coarse.coarse_rmse) &&
                coarse.coarse_rmse <= settings.coarse_max_rmse,
            "coarse RMSE not measured");
    auto strict_settings = settings;
    strict_settings.coarse_max_rmse = 1e-10;
    const auto rejected_coarse = coarseRegister(src, dst, strict_settings);
    require(!rejected_coarse.accepted &&
                rejected_coarse.reason == "coarse_rmse_exceeded",
            "coarse RMSE gate did not reject inaccurate registration");
    auto fine = refineRegister(src, dst, source, settings, coarse);
    std::cout << "fine " << fine.reason << " mse=" << fine.mse
              << " overlap=" << fine.overlap << std::endl;
    require(fine.accepted, "GICP known transform rejected");
    require(fine.pairs >= static_cast<std::size_t>(settings.min_pairs) &&
                fine.coarse_ms > 0.0,
            "refinement did not retain coarse registration metrics");
    require((fine.transform - truth.matrix()).norm() < .12,
            "incorrect full registration transform");
    require(!coarseRegister(one(0), one(0), settings).accepted,
            "sparse coarse input accepted");
    auto global_settings = settings;
    global_settings.feature_matching = "nearest";
    global_settings.max_pairs = 1000;
    global_settings.exact_clique = true;
    global_settings.clique_seconds = 2.;
    global_settings.rotation_cost_threshold = 1e-4;
    global_settings.threads = 2;
    global_settings.coarse_min_inliers = 3;
    global_settings.coarse_min_ratio = .01;
    global_settings.coarse_max_rmse = .4;
    const auto global_coarse = coarseRegister(src, dst, global_settings);
    std::cout << "global coarse " << global_coarse.reason
              << " pairs=" << global_coarse.pairs
              << " inliers=" << global_coarse.coarse_inliers
              << " rmse=" << global_coarse.coarse_rmse << " transform_error="
              << (global_coarse.transform - truth.matrix()).norm() << std::endl;
    require(global_coarse.pairs > 200 && global_coarse.pairs <= 1000,
            "global matching still uses the 200-pair online cap");
    require(global_coarse.accepted,
            "global NN/exact-clique coarse registration failed");
    const auto global_fine =
        refineRegister(src, dst, source, global_settings, global_coarse);
    require(global_fine.accepted &&
                (global_fine.transform - truth.matrix()).norm() < .12,
            "global coarse result cannot pass GICP/quality gates");
#endif
    std::cout
        << "PASS: reference-map coarse/fine registration and quality gates"
        << std::endl;
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << std::endl;
    return 1;
  }
}
