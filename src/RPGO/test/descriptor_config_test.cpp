#include "rpgo/core/Backend.hpp"
#include "solid/extractor.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace fs = std::filesystem;
void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
rpgo::Cloud::Ptr scene() {
  rpgo::Cloud::Ptr cloud(new rpgo::Cloud);
  std::mt19937 gen(37);
  std::uniform_real_distribution<float> unit(-1, 1);
  for (int face = 0; face < 6; ++face)
    for (int n = 0; n < 500; ++n) {
      Eigen::Vector3f p(3 * unit(gen), 2 * unit(gen), 1.5f * unit(gen));
      p[face / 2] = (face % 2 ? 1.f : -1.f) * (face / 2 == 0 ? 3 : 1.5f);
      cloud->push_back(pcl::PointXYZI(p.x(), p.y(), p.z(), n));
    }
  return cloud;
}
void run(const fs::path &root) {
  rpgo::Settings s;
  s.descriptor = "solid";
  s.session_dir = (root / "solid").string();
  s.solid_num_range = 9; s.solid_num_angle = 18; s.solid_num_height = 7;
  s.solid_min_range = 0; s.solid_max_range = 8;
  s.solid_fov_down = -60; s.solid_fov_up = 60; s.solid_voxel_size = 0;
  s.cloud_voxel_size = 0; s.cloud_max_points = 0;
  s.registration.num_threads = 1;
  s.registration.voxel = 0.1;
  s.loop_min_time_separation_s = 0; s.loop_min_interval = 0;
  s.submap.max_frames = 1;
  s.body_from_sensor.translation() = Eigen::Vector3d(30, -2, 1);
  s.body_from_sensor.linear() =
      (Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitX())).toRotationMatrix();
  rpgo::Cloud::Ptr body(new rpgo::Cloud);
  pcl::transformPointCloud(*scene(), *body, s.body_from_sensor.matrix().cast<float>().eval());
  rpgo::Backend backend(s);
  for (int i = 0; i < 3; ++i) {
    rpgo::Keyframe f;
    f.id = i; f.stamp_ns = 1000000000LL * (i + 1);
    f.cloud = body; f.odom_from_body.translation().x() = 0.15 * i;
    require(backend.ingest(f).accepted, "Synthetic keyframe rejected");
    backend.wait();
  }
  require(!backend.snapshot().loops.empty(), "SOLiD/GICP loop was not accepted");
  backend.finishSession();
  const fs::path session(s.session_dir);
  require(!fs::exists(session / "session.incomplete"), "Session not finalized");
  require(!fs::exists(session / "SCs") && !fs::exists(session / "SCDs"),
          "Slim Session must not contain Scan Context data");
  rpgo::Cloud saved;
  require(pcl::io::loadPCDFile((session / "Scans/000000.pcd").string(), saved) == 0,
          "Missing sensor scan");
  require(saved[0].getVector3fMap().norm() < 8, "Saved scan is still in body frame");
  solid::Config cfg;
  cfg.num_range = 9; cfg.num_angle = 18; cfg.num_height = 7;
  cfg.min_range = 0; cfg.max_range = 8; cfg.voxel_size = 0;
  cfg.fov_down = -60; cfg.fov_up = 60;
  std::vector<Eigen::Vector3f> points;
  for (const auto &p : saved) points.emplace_back(p.x, p.y, p.z);
  const auto solid = solid::Extractor(cfg).extract(points);
  std::ifstream stream(session / "SOLiDs/000000.txt");
  for (const auto *vector : {&solid.rsolid, &solid.asolid}) {
    std::string line;
    require(bool(std::getline(stream, line)), "Missing SOLiD row");
    std::istringstream values(line);
    for (int i = 0; i < vector->size(); ++i) {
      double value;
      require(bool(values >> value) && std::abs(value - (*vector)[i]) < 1e-7,
              "Exported SOLiD differs from saved-scan geometry");
    }
    double extra;
    require(!(values >> extra), "SOLiD bin count was ignored");
  }
  std::ifstream meta_stream(session / "session.yaml");
  std::string meta((std::istreambuf_iterator<char>(meta_stream)), {});
  for (const auto *field : {"version: 1", "descriptor_frame: sensor", "num_range: 9",
                            "num_angle: 18", "num_height: 7", "loop_descriptor: solid"})
    require(meta.find(field) != std::string::npos, "Missing SOLiD descriptor metadata");
  require(meta.find("scan_context:") == std::string::npos,
          "Slim Session manifest must not contain Scan Context geometry");
}
int main() {
  const auto root = fs::temp_directory_path() / ("rpgo-descriptor-" + std::to_string(getpid()));
  try {
    fs::create_directories(root);
    run(root);
    for (int kind = 0; kind < 4; ++kind) {
      rpgo::Settings s;
      if (kind == 0) s.descriptor = "sc";
      if (kind == 1) s.solid_num_height = 0;
      if (kind == 2) s.solid_min_similarity = std::numeric_limits<double>::quiet_NaN();
      if (kind == 3) s.solid_max_range = s.solid_min_range;
      bool rejected = false;
      try { rpgo::Backend backend(s); }
      catch (const std::invalid_argument &) { rejected = true; }
      require(rejected, "Invalid SOLiD configuration accepted");
    }
    fs::remove_all(root);
    std::cout << "PASS SOLiD geometry: online loop, sensor frame, session export, validation\n";
    return 0;
  } catch (const std::exception &e) {
    fs::remove_all(root);
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
