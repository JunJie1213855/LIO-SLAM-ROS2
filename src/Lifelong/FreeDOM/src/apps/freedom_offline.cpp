#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <yaml-cpp/yaml.h>

#include "freedom/freedom.h"
#include "freedom/utils.h"

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Options
{
    fs::path session;
    fs::path output;
    fs::path config;
    fs::path poses;
    int start = 0;
    int end = -1;
    bool overwrite = false;
    bool help = false;
};

struct SessionInfo
{
    int keyframes = 0;
    std::string scan_kind;
};

void printUsage(std::ostream& out)
{
    out << "Usage: freedom_offline --session SESSION --output OUTPUT [options]\n"
        << "\n"
        << "Run FreeDOM offline on a standard RPGO Session. The Session must contain\n"
        << "sensor-frame scans in Scans/, KITTI parent_from_sensor poses in\n"
        << "optimized_poses.txt, and a session.yaml with scan_frame=sensor.\n"
        << "\n"
        << "Required:\n"
        << "  --session PATH      Session directory\n"
        << "  --output PATH       New output directory\n"
        << "\n"
        << "Options:\n"
        << "  --config PATH       FreeDOM parameter file\n"
        << "                      (default: installed config/urbannav.yaml)\n"
        << "  --poses PATH        Pose file (default: SESSION/optimized_poses.txt)\n"
        << "  --start N           First keyframe index (default: 0)\n"
        << "  --end N             One past the last keyframe index (default: keyframes)\n"
        << "  --overwrite         Allow writing into a non-empty output directory\n"
        << "  -h, --help          Show this help\n"
        << "\n"
        << "Outputs:\n"
        << "  static_map_point.pcd, static_map_voxel.pcd\n"
        << "  freedom_offline.yaml, freedom_config.yaml\n"
        << "  optimized_poses.txt, times.txt (copied from the Session)\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    auto value = [&](int& index, const std::string& name) -> std::string
    {
        if (index + 1 >= argc)
            throw std::runtime_error("Missing value for " + name);
        return argv[++index];
    };
    auto integer = [](const std::string& text, const std::string& name) -> int
    {
        try
        {
            std::size_t used = 0;
            int number = std::stoi(text, &used);
            if (used != text.size())
                throw std::invalid_argument("trailing characters");
            return number;
        }
        catch (const std::exception&)
        {
            throw std::runtime_error("Invalid integer for " + name + ": " + text);
        }
    };

    for (int i = 1; i < argc; ++i)
    {
        const std::string argument = argv[i];
        if (argument == "--session")
            options.session = value(i, argument);
        else if (argument == "--output")
            options.output = value(i, argument);
        else if (argument == "--config")
            options.config = value(i, argument);
        else if (argument == "--poses")
            options.poses = value(i, argument);
        else if (argument == "--start")
            options.start = integer(value(i, argument), argument);
        else if (argument == "--end")
            options.end = integer(value(i, argument), argument);
        else if (argument == "--overwrite")
            options.overwrite = true;
        else if (argument == "-h" || argument == "--help")
            options.help = true;
        else
            throw std::runtime_error("Unknown argument: " + argument);
    }
    return options;
}

YAML::Node childNode(const YAML::Node& parent, const char* key)
{
    if (!parent || !parent.IsMap() || !parent[key])
        return YAML::Node(YAML::NodeType::Undefined);
    return parent[key];
}

template <typename T>
T readParam(const YAML::Node& parent, const char* key, const T& fallback)
{
    YAML::Node value = childNode(parent, key);
    if (!value)
        return fallback;
    try
    {
        return value.as<T>();
    }
    catch (const YAML::Exception& error)
    {
        throw std::runtime_error(std::string("Invalid parameter '") + key + "': " + error.what());
    }
}

std::string formatIndex(int index)
{
    std::ostringstream stream;
    stream << std::setw(6) << std::setfill('0') << index;
    return stream.str();
}

SessionInfo loadSessionInfo(const fs::path& session)
{
    const fs::path manifest_path = session / "session.yaml";
    if (!fs::is_regular_file(manifest_path))
        throw std::runtime_error("Missing session.yaml in " + session.string());
    if (fs::exists(session / "session.incomplete"))
        throw std::runtime_error("Session is incomplete: " + session.string());
    if (!fs::is_directory(session / "Scans"))
        throw std::runtime_error("Missing Scans/ in " + session.string());

    YAML::Node manifest;
    try
    {
        manifest = YAML::LoadFile(manifest_path.string());
    }
    catch (const YAML::Exception& error)
    {
        throw std::runtime_error("Cannot read session.yaml: " + std::string(error.what()));
    }

    const int version = readParam<int>(manifest, "version", -1);
    const int keyframes = readParam<int>(manifest, "keyframes", 0);
    const std::string scan_frame = readParam<std::string>(manifest, "scan_frame", "");
    const std::string pose_convention = readParam<std::string>(manifest, "pose_convention", "");

    if (version != 1)
        throw std::runtime_error("Unsupported Session version: " + std::to_string(version));
    if (keyframes <= 0)
        throw std::runtime_error("Session keyframes must be positive");
    if (scan_frame != "sensor")
        throw std::runtime_error("Expected scan_frame=sensor, got '" + scan_frame + "'");
    if (pose_convention != "parent_from_sensor")
        throw std::runtime_error("Expected pose_convention=parent_from_sensor, got '" + pose_convention + "'");

    SessionInfo info;
    info.keyframes = keyframes;
    info.scan_kind = readParam<std::string>(manifest, "scan_kind", "");
    if (!info.scan_kind.empty() && info.scan_kind != "single")
        std::cerr << "Warning: scan_kind is '" << info.scan_kind
                  << "', expected 'single'. Processing will continue.\n";
    return info;
}

std::vector<Eigen::Isometry3d> loadPoses(const fs::path& path, int keyframes)
{
    std::ifstream input(path);
    if (!input)
        throw std::runtime_error("Cannot open pose file: " + path.string());

    std::vector<Eigen::Isometry3d> poses;
    poses.reserve(keyframes);
    std::string line;
    int line_number = 0;
    while (std::getline(input, line))
    {
        ++line_number;
        std::istringstream stream(line);
        std::vector<double> values;
        double value = 0.0;
        while (stream >> value)
            values.push_back(value);
        if (values.empty())
            continue;
        if (values.size() != 12)
            throw std::runtime_error("Pose line " + std::to_string(line_number) +
                                     " does not contain 12 values: " + path.string());
        for (double number : values)
        {
            if (!std::isfinite(number))
                throw std::runtime_error("Non-finite pose value on line " +
                                         std::to_string(line_number) + ": " + path.string());
        }

        Eigen::Matrix3d rotation;
        rotation << values[0], values[1], values[2],
                    values[4], values[5], values[6],
                    values[8], values[9], values[10];
        if ((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 1e-3)
            throw std::runtime_error("Non-orthonormal rotation on pose line " +
                                     std::to_string(line_number) + ": " + path.string());
        if (rotation.determinant() <= 0.0)
            throw std::runtime_error("Invalid rotation determinant on pose line " +
                                     std::to_string(line_number) + ": " + path.string());

        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.linear() = rotation;
        pose.translation() = Eigen::Vector3d(values[3], values[7], values[11]);
        poses.push_back(pose);
    }

    if (static_cast<int>(poses.size()) != keyframes)
        throw std::runtime_error("Pose count " + std::to_string(poses.size()) +
                                 " does not match keyframes " + std::to_string(keyframes) +
                                 ": " + path.string());
    return poses;
}

YAML::Node selectParameterNode(const YAML::Node& root)
{
    for (const char* node_name : {"freedom", "/**"})
    {
        YAML::Node node = childNode(root, node_name);
        YAML::Node parameters = childNode(node, "ros__parameters");
        if (parameters)
            return parameters;
    }
    YAML::Node parameters = childNode(root, "ros__parameters");
    if (parameters)
        return parameters;
    if (childNode(root, "sensor") || childNode(root, "map") || childNode(root, "raycast_enhancement"))
        return root;
    throw std::runtime_error("Cannot find FreeDOM parameters (freedom/ros__parameters or sensor/map sections)");
}

freedom::FreeDOM::Config loadConfig(const fs::path& config_path)
{
    YAML::Node root;
    try
    {
        root = YAML::LoadFile(config_path.string());
    }
    catch (const YAML::Exception& error)
    {
        throw std::runtime_error("Cannot read parameter file " + config_path.string() + ": " + error.what());
    }
    const YAML::Node parameters = selectParameterNode(root);
    const YAML::Node sensor = childNode(parameters, "sensor");
    const YAML::Node map = childNode(parameters, "map");
    const YAML::Node raycast = childNode(parameters, "raycast_enhancement");

    freedom::FreeDOM::Config config;
    config.sensor_min_range = readParam<double>(sensor, "min_range", config.sensor_min_range);
    config.sensor_max_range = readParam<double>(sensor, "max_range", config.sensor_max_range);
    config.sensor_min_z = readParam<double>(sensor, "min_z", config.sensor_min_z);
    config.sensor_max_z = readParam<double>(sensor, "max_z", config.sensor_max_z);

    config.sub_voxel_size = readParam<double>(map, "sub_voxel_size", config.sub_voxel_size);
    config.voxel_depth = readParam<unsigned int>(map, "voxel_depth", config.voxel_depth);
    config.block_depth = readParam<unsigned int>(map, "block_depth", config.block_depth);
    config.enable_local_map = readParam<bool>(map, "enable_local_map", config.enable_local_map);
    config.local_map_range = readParam<double>(map, "local_map_range", config.local_map_range);
    config.local_map_min_z = readParam<double>(map, "local_map_min_z", config.local_map_min_z);
    config.local_map_max_z = readParam<double>(map, "local_map_max_z", config.local_map_max_z);
    config.raycast_max_range = readParam<double>(map, "raycast_max_range", config.raycast_max_range);
    config.raycast_min_z = readParam<double>(map, "raycast_min_z", config.raycast_min_z);
    config.raycast_max_z = readParam<double>(map, "raycast_max_z", config.raycast_max_z);
    config.counts_to_free = readParam<unsigned int>(map, "counts_to_free", config.counts_to_free);
    config.counts_to_revert = readParam<unsigned int>(map, "counts_to_revert", config.counts_to_revert);
    config.conservative_connectivity = readParam<unsigned int>(map, "conservative_connectivity", config.conservative_connectivity);
    config.aggressive_connectivity = readParam<unsigned int>(map, "aggressive_connectivity", config.aggressive_connectivity);

    config.enable_raycast_enhancement = readParam<bool>(raycast, "enable_raycast_enhancement", config.enable_raycast_enhancement);
    const double horizon_degree = readParam<double>(raycast, "lidar_horizon_fov_degree", 0.0);
    const double upper_degree = readParam<double>(raycast, "lidar_vertical_fov_upper_degree", 0.0);
    const double lower_degree = readParam<double>(raycast, "lidar_vertical_fov_lower_degree", 0.0);
    config.lidar_horizon_fov = horizon_degree * kPi / 180.0;
    config.lidar_vertical_fov_upper = upper_degree * kPi / 180.0;
    config.lidar_vertical_fov_lower = lower_degree * kPi / 180.0;
    config.depth_image_vertical_lines = readParam<unsigned int>(raycast, "depth_image_vertical_lines", config.depth_image_vertical_lines);
    config.depth_image_min_range = readParam<double>(raycast, "depth_image_min_range", config.depth_image_min_range);
    config.max_raycast_enhancement_range = readParam<double>(raycast, "max_raycast_enhancement_range", config.max_raycast_enhancement_range);
    config.raycast_enhancement_depth_margin = readParam<double>(raycast, "raycast_enhancement_depth_margin", config.raycast_enhancement_depth_margin);
    config.inpaint_size = readParam<unsigned int>(raycast, "inpaint_size", config.inpaint_size);
    config.erosion_size = readParam<unsigned int>(raycast, "erosion_size", config.erosion_size);
    config.min_raycast_enhancement_area = readParam<double>(raycast, "min_raycast_enhancement_area", config.min_raycast_enhancement_area);
    config.depth_image_top_margin = readParam<double>(raycast, "depth_image_top_margin", config.depth_image_top_margin);
    config.enable_fov_mask = readParam<bool>(raycast, "enable_fov_mask", config.enable_fov_mask);
    config.learn_fov = readParam<bool>(parameters, "learn_fov", config.learn_fov);
    if (!childNode(parameters, "learn_fov"))
        config.learn_fov = readParam<bool>(raycast, "learn_fov", config.learn_fov);

    const std::string fov_mask_name = readParam<std::string>(raycast, "fov_mask_name", "");
    if (config.learn_fov || config.enable_fov_mask)
    {
        if (fov_mask_name.empty())
            throw std::runtime_error("fov_mask_name is required when learn_fov or enable_fov_mask is enabled");
        std::string mask_directory = readParam<std::string>(parameters, "fov_mask_path", "");
        if (mask_directory.empty())
            mask_directory = config_path.parent_path().string();
        if (mask_directory.empty())
            mask_directory = ".";
        if (mask_directory.back() != '/')
            mask_directory += '/';
        config.fov_mask_path = mask_directory + fov_mask_name;
        if (config.enable_fov_mask && !config.learn_fov && !fs::is_regular_file(config.fov_mask_path))
            throw std::runtime_error("FOV mask not found: " + config.fov_mask_path);
    }

    config.num_threads = readParam<unsigned int>(parameters, "num_threads", config.num_threads);
    return config;
}

std::size_t pcdPointCount(const fs::path& path)
{
    std::ifstream input(path);
    std::string line;
    while (std::getline(input, line))
    {
        if (line.rfind("POINTS ", 0) == 0)
            return static_cast<std::size_t>(std::stoull(line.substr(7)));
    }
    return 0;
}

std::string withTrailingSeparator(const fs::path& path)
{
    std::string text = path.lexically_normal().string();
    if (text.empty() || text.back() != fs::path::preferred_separator)
        text += fs::path::preferred_separator;
    return text;
}

}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Options options = parseOptions(argc, argv);
        if (options.help)
        {
            printUsage(std::cout);
            return 0;
        }
        if (options.session.empty())
            throw std::runtime_error("--session is required");
        if (options.output.empty())
            throw std::runtime_error("--output is required");

        const fs::path session = fs::absolute(options.session).lexically_normal();
        const fs::path output = fs::absolute(options.output).lexically_normal();
        fs::path config_path = options.config;
        if (config_path.empty())
        {
            try
            {
                config_path = fs::path(ament_index_cpp::get_package_share_directory("freedom"))
                            / "config" / "urbannav.yaml";
            }
            catch (const std::exception& error)
            {
                throw std::runtime_error("Cannot locate the default FreeDOM config. "
                                         "Source the workspace or pass --config: " + std::string(error.what()));
            }
        }
        config_path = fs::absolute(config_path).lexically_normal();
        if (!fs::is_regular_file(config_path))
            throw std::runtime_error("Parameter file not found: " + config_path.string());
        if (!fs::is_directory(session))
            throw std::runtime_error("Session directory not found: " + session.string());

        const SessionInfo session_info = loadSessionInfo(session);
        const int end = options.end < 0 ? session_info.keyframes : options.end;
        if (options.start < 0 || options.start >= end || end > session_info.keyframes)
            throw std::runtime_error("Invalid keyframe range [" + std::to_string(options.start) + ", " +
                                     std::to_string(end) + ") for " + std::to_string(session_info.keyframes) + " keyframes");

        const fs::path pose_path = fs::absolute(
            options.poses.empty() ? session / "optimized_poses.txt" : options.poses).lexically_normal();
        if (!fs::is_regular_file(pose_path))
            throw std::runtime_error("Pose file not found: " + pose_path.string());
        const std::vector<Eigen::Isometry3d> poses = loadPoses(pose_path, session_info.keyframes);

        for (int i = options.start; i < end; ++i)
        {
            const fs::path scan_path = session / "Scans" / (formatIndex(i) + ".pcd");
            if (!fs::is_regular_file(scan_path))
                throw std::runtime_error("Scan file not found: " + scan_path.string());
        }

        if (fs::exists(output))
        {
            if (!fs::is_directory(output))
                throw std::runtime_error("Output path is not a directory: " + output.string());
            if (!fs::is_empty(output) && !options.overwrite)
                throw std::runtime_error("Output directory is not empty (use --overwrite): " + output.string());
        }
        const fs::path relative_output = fs::weakly_canonical(output).lexically_relative(fs::weakly_canonical(session));
        if (!relative_output.empty() && relative_output.native().rfind("..", 0) != 0)
            throw std::runtime_error("Output directory must be outside the Session directory: " + output.string());
        fs::create_directories(output);

        const freedom::FreeDOM::Config config = loadConfig(config_path);
        std::cout << "FreeDOM offline\n"
                  << "  session: " << session.string() << "\n"
                  << "  poses:   " << pose_path.string() << "\n"
                  << "  config:  " << config_path.string() << "\n"
                  << "  frames:  [" << options.start << ", " << end << ")\n"
                  << "  output:  " << output.string() << "\n";

        const auto started = std::chrono::steady_clock::now();
        freedom::FreeDOM freedom;
        freedom.set_params(config);
        freedom.set_timer_verbose(false);
        freedom::ProgressBar progress("FreeDOM", 40, end - options.start, 25);
        int processed_frames = 0;
        for (int i = options.start; i < end; ++i)
        {
            const fs::path scan_path = session / "Scans" / (formatIndex(i) + ".pcd");
            auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            if (pcl::io::loadPCDFile(scan_path.string(), *cloud) != 0)
                throw std::runtime_error("Cannot read scan: " + scan_path.string());
            if (!cloud->empty())
            {
                freedom.pointcloud_integrate(*cloud, poses[i]);
                ++processed_frames;
            }
            progress.step();
        }

        if (!freedom.save_map(withTrailingSeparator(output)))
            throw std::runtime_error("FreeDOM did not produce any static map points");
        const bool dynamic_saved = freedom.save_dynamic_map(withTrailingSeparator(output));

        const fs::path point_map = output / "static_map_point.pcd";
        const fs::path voxel_map = output / "static_map_voxel.pcd";
        const fs::path dynamic_map = output / "dynamic_points.pcd";
        const double runtime_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - started).count();

        fs::copy_file(config_path, output / "freedom_config.yaml", fs::copy_options::overwrite_existing);
        fs::copy_file(pose_path, output / "optimized_poses.txt", fs::copy_options::overwrite_existing);
        if (fs::is_regular_file(session / "times.txt"))
            fs::copy_file(session / "times.txt", output / "times.txt", fs::copy_options::overwrite_existing);

        YAML::Node report;
        report["session"] = session.string();
        report["pose_file"] = pose_path.string();
        report["config"] = config_path.string();
        report["keyframes"] = session_info.keyframes;
        report["first_keyframe"] = options.start;
        report["last_keyframe"] = end - 1;
        report["processed_frames"] = processed_frames;
        report["runtime_seconds"] = runtime_seconds;
        report["static_map_point"] = point_map.filename().string();
        report["static_map_point_points"] = pcdPointCount(point_map);
        report["static_map_voxel"] = voxel_map.filename().string();
        report["static_map_voxel_points"] = pcdPointCount(voxel_map);
        report["dynamic_points"] = dynamic_saved ? dynamic_map.filename().string() : "";
        report["dynamic_points_count"] = dynamic_saved ? pcdPointCount(dynamic_map) : 0;
        report["pose_convention"] = "parent_from_sensor";
        std::ofstream report_file(output / "freedom_offline.yaml");
        if (!report_file)
            throw std::runtime_error("Cannot write freedom_offline.yaml");
        report_file << report;
        report_file.close();

        std::cout << "Saved " << report["static_map_point_points"].as<std::size_t>()
                  << " static points and " << report["dynamic_points_count"].as<std::size_t>()
                  << " dynamic points in " << runtime_seconds << " s.\n"
                  << "  " << point_map.string() << "\n"
                  << "  " << voxel_map.string() << "\n";
        if (dynamic_saved)
            std::cout << "  " << dynamic_map.string() << "\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Error: " << error.what() << "\n";
        return 1;
    }
}
