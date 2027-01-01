#pragma once

// C++ standard library
#include <iostream>
#include <chrono>
#include <mutex>
#include <queue>
#include <thread>
#include <type_traits>
#include <variant>
#include <vector>

// ROS
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "tf2_ros/transform_broadcaster.h"

// SE3-LIO::ROS 2 Node
#include "ros2_conversion.h"

// SE3-LIO
#include "common/utils.h"
#include "pipeline/SE3_LIO.h"
#include "synchronizer/measurement_synchronizer.h"

namespace se3_lio::ros2_node {

using IMU_MSG_TYPE = sensor_msgs::msg::Imu;

using LIDAR_MSG_TYPE = std::variant<sensor_msgs::msg::PointCloud2::SharedPtr,
                                    livox_ros_driver2::msg::CustomMsg::SharedPtr>;

class LioNode : public rclcpp::Node {
public:
    LioNode();
    ~LioNode();

    void run();

private:
    std::mutex mutex_;
    std::thread thread_;

    // ros pub
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_;
    double last_map_stamp_ = -1.0;

    // ros sub
    rclcpp::Subscription<IMU_MSG_TYPE>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_points_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lidar_livox_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // imu 和 lidar 数据队列
    std::queue<IMU_MSG_TYPE::SharedPtr> imu_queue_;
    std::queue<LIDAR_MSG_TYPE> lidar_queue_;

    // 数据同步器
    se3_lio::synchronizer::MeasurementSynchronizer synchronizer_;

    // 测量处理 pipeline
    se3_lio::pipeline::SE3_LIO se3_lio_pipeline_;
    se3_lio::pipeline::SE3_LIO_Config se3_lio_config_;

    // 外参
    Eigen::Matrix4d lidar_extrinsic_ = Eigen::Matrix4d::Identity();

    nav_msgs::msg::Path path_;

    // 里程计、机体系 id
    std::string odom_frame_id_;
    std::string body_frame_id_;

    // lidar 类型
    std::string lidar_type_;

    double lidar_min_range_ = 0.1;
    double lidar_max_range_ = 1.0e6;
    double lidar_scan_period_ = 0.1;
    bool lidar_stamp_at_end_ = false;
    int lidar_point_filter_num_ = 1;

    bool keep_process_ = false;
    bool benchmark_timer_ = false;
    std::vector<double> process_times_ms_;

    void imuCallback(const IMU_MSG_TYPE::SharedPtr _msg);
    void lidarCallback(LIDAR_MSG_TYPE msg);
    void printBenchmarkSummary();

    void pubOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom,
                     const se3_lio::State &_state,
                     std::string frame_id,
                     std::string child_frame_id);
    void pubPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path,
                 const se3_lio::State &_state,
                 std::string frame_id);
    void pubCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud,
                  const se3_lio::LiDAR &_lidar,
                  std::string frame_id);

    void broadcastTF(const se3_lio::State &_state,
                     std::string frame_id,
                     std::string child_frame_id);
    void publishLocalMap(double stamp);

    void pushAllROSMessages();

    void process();
};

}  // namespace se3_lio::ros2_node
