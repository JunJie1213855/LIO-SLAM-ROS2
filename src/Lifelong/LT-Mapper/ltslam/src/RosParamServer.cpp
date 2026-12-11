#include "ltslam/RosParamServer.h"

#include <cmath>

RosParamServer::RosParamServer(const rclcpp::Node::SharedPtr & node)
: nh(node)
{
    auto paths = parameter<std::vector<std::string>>("session_paths", {});
    if (paths.empty()) {
        const auto parent = fs::path(parameter<std::string>("sessions_dir", "/"));
        paths = {(parent / parameter<std::string>("central_sess_name", "01")).string(),
                 (parent / parameter<std::string>("query_sess_name", "02")).string()};
    }
    if (paths.size() != 2)
        throw std::invalid_argument("session_paths requires exactly two directories, reference first");
    for (const auto &path : paths) {
        if (path.empty() || !fs::is_directory(path))
            throw std::invalid_argument("Session directory does not exist: " + path);
        session_paths_.push_back(fs::canonical(path));
    }
    if (session_paths_[0].filename() == session_paths_[1].filename())
        throw std::invalid_argument("Reference and query Session directory names must be distinct");

    save_directory_ = parameter<std::string>("save_directory", "/LTslam/"); // it means /.../home/LTslam/
    
    if (save_directory_.empty())
        throw std::invalid_argument("save_directory must not be empty");
    fs::create_directories(save_directory_);
    if (save_directory_.back() != '/') save_directory_ += '/';

    is_display_debug_msgs_ = parameter<bool>("is_display_debug_msgs", false);

    numberOfCores = parameter<int>("numberOfCores", 4);

    kNumSCLoopsUpperBound = parameter<int>("kNumSCLoopsUpperBound", 10);
    kNumRSLoopsUpperBound = parameter<int>("kNumRSLoopsUpperBound", 10);

    loopFitnessScoreThreshold = static_cast<float>(parameter<double>("loopFitnessScoreThreshold", 0.5));
    scSubmapKeyframes = parameter<int>("scSubmapKeyframes", 5);
    scIcpMaxCorrespondenceDistance = parameter<double>("scIcpMaxCorrespondenceDistance", 2.0);

    if (numberOfCores <= 0 || kNumSCLoopsUpperBound < 0 || kNumRSLoopsUpperBound < 0)
        throw std::invalid_argument("Thread count must be positive and loop limits nonnegative");
    if (scSubmapKeyframes < 0 || !std::isfinite(scIcpMaxCorrespondenceDistance) || scIcpMaxCorrespondenceDistance <= 0.0)
        throw std::invalid_argument("SC submap window must be nonnegative and ICP correspondence distance positive and finite");
} // ctor RosParamServer

