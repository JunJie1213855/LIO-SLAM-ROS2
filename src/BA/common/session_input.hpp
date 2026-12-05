#pragma once

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace ba_session {
namespace fs = std::filesystem;
using Poses = std::vector<Eigen::Matrix4d>;

inline fs::path resolve(fs::path path) {
  if (!fs::is_directory(path / "Scans") && fs::is_directory(path / "session/Scans")) path /= "session";
  return fs::weakly_canonical(fs::absolute(path));
}

inline bool detected(const std::string& path) {
  if (path.empty()) return false;
  const auto root = resolve(path);
  return fs::is_directory(root / "Scans") || fs::is_regular_file(root / "optimized_poses.txt");
}

struct Input {
  fs::path root;
  Poses poses;
  std::vector<std::string> scans;
  std::vector<double> times;

  explicit Input(const std::string& directory) : root(resolve(directory)) {
    if (fs::exists(root / "session.incomplete") || fs::exists(root / ".ba_incomplete"))
      throw std::runtime_error("Input session is incomplete: " + root.string());
    if (!fs::is_directory(root / "Scans"))
      throw std::runtime_error("Missing Scans/: " + root.string());
    std::ifstream file(root / "optimized_poses.txt");
    if (!file) throw std::runtime_error("Cannot read optimized_poses.txt: " + root.string());
    std::string line;
    size_t line_number = 0;
    while (std::getline(file, line)) {
      ++line_number;
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      std::istringstream row(line);
      Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
          if (!(row >> pose(r,c)) || !std::isfinite(pose(r,c)))
            throw std::runtime_error("Expected 12 finite pose values at line " + std::to_string(line_number));
      std::string extra;
      if (row >> extra) throw std::runtime_error("Extra pose columns at line " + std::to_string(line_number));
      const Eigen::Matrix3d rotation = pose.block<3,3>(0,0);
      if ((rotation.transpose()*rotation-Eigen::Matrix3d::Identity()).norm() > 1e-4 ||
          std::abs(rotation.determinant()-1.) > 1e-4)
        throw std::runtime_error("Invalid rotation at pose line " + std::to_string(line_number));
      std::ostringstream name;
      name << std::setfill('0') << std::setw(6) << poses.size() << ".pcd";
      const auto scan = root / "Scans" / name.str();
      if (!fs::is_regular_file(scan)) throw std::runtime_error("Missing scan: " + scan.string());
      pcl::PCLPointCloud2 header;
      pcl::PCDReader reader;
      if (reader.readHeader(scan.string(), header) != 0 || header.width == 0 || header.height == 0)
        throw std::runtime_error("Invalid or empty PCD: " + scan.string());
      for (const std::string field : {"x", "y", "z"}) {
        bool found = false;
        for (const auto& item : header.fields) found = found || item.name == field;
        if (!found) throw std::runtime_error("Missing PCD coordinate field: " + scan.string());
      }
      poses.push_back(pose); scans.push_back(scan.string());
    }
    if (poses.size() < 2) throw std::runtime_error("Session needs at least two poses");
    size_t count = 0;
    for (const auto& entry : fs::directory_iterator(root / "Scans"))
      if (entry.is_regular_file() && entry.path().extension() == ".pcd") ++count;
    if (count != poses.size()) throw std::runtime_error("Scans/ and optimized_poses.txt counts differ");
    if (fs::exists(root / "times.txt")) {
      std::ifstream stamps(root / "times.txt");
      double time;
      while (stamps >> time) {
        if (!std::isfinite(time)) throw std::runtime_error("Invalid timestamp");
        times.push_back(time);
      }
      if (!stamps.eof() || times.size() != poses.size())
        throw std::runtime_error("Invalid times.txt or timestamp count mismatch");
    }
  }
};

inline void write_poses(const fs::path& path, const Poses& poses) {
  std::ofstream file;
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file.open(path); file << std::setprecision(17);
  for (const auto& pose : poses) {
    if (!pose.allFinite()) throw std::runtime_error("Nonfinite optimized pose");
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 4; ++c)
        file << pose(r,c) << (r == 2 && c == 3 ? '\n' : ' ');
  }
}

inline fs::path new_output(const Input& input, const std::string& requested, const std::string& solver) {
  const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
  const auto path = fs::weakly_canonical(fs::absolute(requested.empty() ?
      input.root.parent_path() / (input.root.filename().string()+"_"+solver+"_"+std::to_string(stamp)) : fs::path(requested)));
  // Output must not change the source session, even through a symlink.
  const auto relative = path.lexically_relative(input.root);
  if (relative.empty() || relative == "." || *relative.begin() != "..")
    throw std::runtime_error("output_dir must be outside the input session");
  if (fs::exists(path)) throw std::runtime_error("Choose a new output_dir: " + path.string());
  fs::create_directories(path.parent_path());
  if (!fs::create_directory(path)) throw std::runtime_error("Cannot create output_dir");
  std::ofstream(path / ".ba_incomplete") << solver << '\n';
  fs::create_directory_symlink(input.root / "Scans", path / "Scans");
  write_poses(path / "initial_poses.txt", input.poses);
  if (!input.times.empty()) fs::copy_file(input.root / "times.txt", path / "times.txt");
  std::ofstream(path / "input_session.txt") << input.root.string() << '\n';
  return path;
}

// Stream original XYZI scans one at a time; map export does not retain the full map in RAM.
inline void write_map(const Input& input, const Poses& poses, const fs::path& output) {
  std::ofstream file;
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file.open(output, std::ios::binary);
  file << "# BA optimized map, frame=map\nVERSION .7\nFIELDS x y z intensity\n"
          "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH ";
  const auto width = file.tellp(); file << std::setw(20) << 0;
  file << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS ";
  const auto points = file.tellp(); file << std::setw(20) << 0 << "\nDATA binary\n";
  size_t total = 0;
  for (size_t i = 0; i < poses.size(); ++i) {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    if (pcl::io::loadPCDFile(input.scans[i], cloud) != 0 || cloud.empty())
      throw std::runtime_error("Cannot read nonempty scan: " + input.scans[i]);
    for (const auto& point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      const Eigen::Vector3d world = poses[i].block<3,3>(0,0)*Eigen::Vector3d(point.x,point.y,point.z) + poses[i].block<3,1>(0,3);
      const float xyzi[] = {float(world.x()), float(world.y()), float(world.z()),
                            std::isfinite(point.intensity) ? point.intensity : 0.f};
      file.write(reinterpret_cast<const char*>(xyzi), sizeof(xyzi)); ++total;
    }
  }
  if (!total) throw std::runtime_error("No finite map points");
  file.seekp(width); file << std::setw(20) << total;
  file.seekp(points); file << std::setw(20) << total;
}

inline void finish(const Input& input, const Poses& poses, const fs::path& output, bool save_map) {
  if (poses.size() != input.poses.size()) throw std::runtime_error("Optimized pose count mismatch");
  const Eigen::Matrix4d anchor = input.poses.front() * poses.front().inverse();
  Poses world;
  for (const auto& pose : poses) world.push_back(anchor * pose);
  write_poses(output / "optimized_poses.txt", world);
  if (save_map) write_map(input, world, output / "optimized_map.pcd");
  fs::remove(output / ".ba_incomplete");
}
} // namespace ba_session
