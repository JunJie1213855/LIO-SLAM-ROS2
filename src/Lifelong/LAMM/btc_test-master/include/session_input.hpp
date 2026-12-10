#pragma once

#include <Eigen/Core>
#include <Eigen/LU>
#include <limits>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace lamm {
struct SessionInput {
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> poses;
    std::vector<double> times_ns;
    std::vector<std::filesystem::path> scans;
};

inline SessionInput readSession(const std::filesystem::path &path) {
    namespace fs = std::filesystem;
    const auto invalid = [&](const std::string &message) {
        return std::runtime_error(path.string() + ": " + message);
    };
    if (fs::exists(path / "session.incomplete") || fs::exists(path / "recheck.incomplete"))
        throw invalid("Session was not finalized");
    const auto meta = YAML::LoadFile((path / "session.yaml").string());
    if (meta["version"].as<int>() != 1 || meta["scan_frame"].as<std::string>() != "sensor" ||
        meta["pose_convention"].as<std::string>() != "parent_from_sensor")
        throw invalid("expected version 1 Session with sensor scans and parent_from_sensor poses");
    const auto count = meta["keyframes"].as<std::size_t>();
    std::map<std::size_t, fs::path> scans;
    for (const auto &entry : fs::directory_iterator(path / "Scans")) {
        if (!entry.is_regular_file() || entry.path().extension() != ".pcd")
            continue;
        const auto stem = entry.path().stem().string();
        if (stem.find_first_not_of("0123456789") != std::string::npos ||
            !scans.emplace(std::stoull(stem), entry.path()).second)
            throw invalid("invalid or duplicate frame ID: " + entry.path().filename().string());
    }

    SessionInput input;
    std::ifstream poses(path / "optimized_poses.txt"), times(path / "times.txt");
    if (!poses || !times || !count || scans.size() != count)
        throw invalid("missing or mismatched scans, poses or timestamps");
    std::string line, extra;
    double previous = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < count; ++i) {
        const auto scan = scans.find(i);
        if (scan == scans.end())
            throw invalid("missing scan " + std::to_string(i));
        if (!std::getline(poses, line))
            throw invalid("missing pose at frame " + std::to_string(i));
        std::istringstream row(line);
        Eigen::Matrix<double, 3, 4> pose;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c)
                if (!(row >> pose(r, c)) || !std::isfinite(pose(r, c)))
                    throw invalid("invalid KITTI pose at frame " + std::to_string(i));
        const Eigen::Matrix3d rotation = pose.leftCols<3>();
        if (row >> extra || !(rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-4) ||
            std::abs(rotation.determinant() - 1.) > 1e-4)
            throw invalid("invalid rigid pose at frame " + std::to_string(i));
        double stamp;
        if (!(times >> stamp) || !std::isfinite(stamp * 1e9) || stamp < previous)
            throw invalid("invalid timestamp at frame " + std::to_string(i));
        previous = stamp;
        input.poses.emplace_back(pose.col(3), rotation);
        input.times_ns.push_back(stamp * 1e9);
        input.scans.push_back(scan->second);
    }
    if (poses >> extra || times >> extra)
        throw invalid("extra poses or timestamps after the last scan");
    return input;
}
}
