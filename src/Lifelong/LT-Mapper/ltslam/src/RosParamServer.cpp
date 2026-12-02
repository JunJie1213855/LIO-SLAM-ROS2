#include "ltslam/RosParamServer.h"

#include <cmath>

RosParamServer::RosParamServer(const rclcpp::Node::SharedPtr & node)
: nh(node)
{
    sessions_dir_ = parameter<std::string>("sessions_dir", "/");
    central_sess_name_ = parameter<std::string>("central_sess_name", "01");
    query_sess_name_ = parameter<std::string>("query_sess_name", "02");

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
    if (central_sess_name_ == query_sess_name_)
        throw std::invalid_argument("Central and query sessions must be different");
} // ctor RosParamServer

