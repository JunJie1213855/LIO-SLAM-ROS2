#pragma once

#include "ltslam/utility.h"

class RosParamServer
{
public:
    rclcpp::Node::SharedPtr nh;

    std::string sessions_dir_;
    std::string central_sess_name_;
    std::string query_sess_name_;

    std::string save_directory_;
    
    bool is_display_debug_msgs_;

    int kNumSCLoopsUpperBound;
    int kNumRSLoopsUpperBound;
    int numberOfCores;

    float loopFitnessScoreThreshold;
    int scSubmapKeyframes;
    double scIcpMaxCorrespondenceDistance;

public:

    template<typename T>
    T parameter(const std::string & name, const T & fallback)
    {
        if (!nh->has_parameter(name))
            return nh->declare_parameter<T>(name, fallback);
        return nh->get_parameter(name).get_value<T>();
    }

    explicit RosParamServer(const rclcpp::Node::SharedPtr & node);

}; // class: RosParamServer
