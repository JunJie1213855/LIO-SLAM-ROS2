#pragma once

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// SE3-LIO
#include "common/data_type.h"

struct OusterPointType {
    PCL_ADD_POINT4D;
    float intensity;
    uint32_t t;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(
    OusterPointType,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(uint32_t, t, t))

// Velodyne PointCloud2: float32 time in seconds (may be negative), uint16 ring.
struct EIGEN_ALIGN16 VelodynePointType {
    PCL_ADD_POINT4D;
    float intensity;
    uint16_t ring;
    float time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
POINT_CLOUD_REGISTER_POINT_STRUCT(
    VelodynePointType,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
    (uint16_t, ring, ring)(float, time, time))

struct EIGEN_ALIGN16 VelodyneUntimedPointType {
    PCL_ADD_POINT4D;
    float intensity;
    uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
POINT_CLOUD_REGISTER_POINT_STRUCT(
    VelodyneUntimedPointType,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(uint16_t, ring, ring))

namespace se3_lio::ros2_node {

inline IMU convertIMUMessage(const sensor_msgs::msg::Imu::SharedPtr &_imu_msg) {
    IMU imu;
    rclcpp::Time stamp(_imu_msg->header.stamp);
    imu.header.timestamp = stamp.seconds();
    imu.header.frame_id = _imu_msg->header.frame_id;

    imu.linear_acceleration.x() = _imu_msg->linear_acceleration.x;
    imu.linear_acceleration.y() = _imu_msg->linear_acceleration.y;
    imu.linear_acceleration.z() = _imu_msg->linear_acceleration.z;

    imu.angular_velocity.x() = _imu_msg->angular_velocity.x;
    imu.angular_velocity.y() = _imu_msg->angular_velocity.y;
    imu.angular_velocity.z() = _imu_msg->angular_velocity.z;

    return imu;
};

inline LiDAR convertLivoxMessage(livox_ros_driver2::msg::CustomMsg::SharedPtr _lidar_msg,
                                 double _min_range, int _point_filter_num = 1) {
    LiDAR lidar;
    rclcpp::Time stamp(_lidar_msg->header.stamp);
    lidar.header.timestamp = stamp.seconds();
    lidar.header.frame_id = _lidar_msg->header.frame_id;

    int num_points = _lidar_msg->point_num;
    lidar.points.reserve(num_points);

    CustomPointType last_point;
    last_point.x = last_point.y = last_point.z = 0.0;  // origin: range filter drops it anyway

    for (int i = 0; i < num_points; i += _point_filter_num) {
        if ((_lidar_msg->points[i].tag & 0x30) == 0x10 ||
            (_lidar_msg->points[i].tag & 0x30) == 0x00) {
            // url::PointType point;
            CustomPointType point;
            point.x = _lidar_msg->points[i].x;
            point.y = _lidar_msg->points[i].y;
            point.z = _lidar_msg->points[i].z;

            if (((abs(point.x - last_point.x) > 1e-7) || (abs(point.y - last_point.y) > 1e-7) ||
                 (abs(point.z - last_point.z) > 1e-7)) &&
                (point.x * point.x + point.y * point.y + point.z * point.z >
                 (_min_range * _min_range))) {
                point.intensity = _lidar_msg->points[i].reflectivity;
                point.timestamp = static_cast<double>(_lidar_msg->points[i].offset_time) * 1e-9;

                if (point.timestamp > 0.1) continue;
                lidar.points.push_back(point);
            }
            last_point = point;
        }
    }

    return lidar;
};

inline LiDAR convertOusterMessage(const sensor_msgs::msg::PointCloud2::SharedPtr &_lidar_msg,
                                  double _min_range, int _point_filter_num = 1,
                                  double scan_period = 0.1, bool stamp_at_end = false,
                                  double max_range = std::numeric_limits<double>::infinity()) {
    if (_point_filter_num < 1 || !std::isfinite(scan_period) || scan_period <= 0 ||
        !(max_range > _min_range))
        throw std::invalid_argument("Invalid Ouster point stride, scan period or range limits");
    auto time_field = std::find_if(_lidar_msg->fields.begin(), _lidar_msg->fields.end(),
        [](const auto &field) { return field.name == "t" &&
            field.datatype == sensor_msgs::msg::PointField::UINT32; });
    if (time_field == _lidar_msg->fields.end())
        throw std::invalid_argument("Ouster PointCloud2 requires uint32 t in nanoseconds");
    LiDAR lidar;
    rclcpp::Time stamp(_lidar_msg->header.stamp);
    // MCD headers mark sweep end, while each t is relative to sweep start.
    // Apply this before IMU synchronization and deskewing, not to output poses.
    lidar.header.timestamp = stamp.seconds() - (stamp_at_end ? scan_period : 0.0);
    lidar.header.frame_id = _lidar_msg->header.frame_id;

    pcl::PointCloud<OusterPointType>::Ptr points_ouster(new pcl::PointCloud<OusterPointType>);
    pcl::fromROSMsg(*_lidar_msg, *points_ouster);

    lidar.points.reserve(points_ouster->size());
    for (size_t i = 0; i < points_ouster->size(); i += _point_filter_num) {
        CustomPointType point;
        point.x = points_ouster->points[i].x;
        point.y = points_ouster->points[i].y;
        point.z = points_ouster->points[i].z;

        const double range2 = point.x * point.x + point.y * point.y + point.z * point.z;
        if (!std::isfinite(range2) || range2 <= _min_range * _min_range ||
            range2 >= max_range * max_range)
            continue;

        point.intensity = points_ouster->points[i].intensity;
        point.timestamp = static_cast<double>(points_ouster->points[i].t) * 1e-9;
        lidar.points.push_back(point);
    }

    // Organized clouds repeat firing times per ring. The synchronizer uses
    // points.back() as scan end, so it must see the latest retained return.
    std::sort(lidar.points.begin(), lidar.points.end(),
        [](const auto &a, const auto &b) { return a.timestamp < b.timestamp; });
    return lidar;
};

// Approximate firing times for legacy Velodyne clouds without a time field.
// Input order must preserve acquisition order within each ring. Ring-to-ring
// firing delays are unavailable and are approximated as zero.
inline LiDAR convertUntimedVelodyneMessage(
    const sensor_msgs::msg::PointCloud2::SharedPtr &msg, double min_range,
    int point_filter_num, double scan_period, bool stamp_at_end) {
    if (!std::isfinite(scan_period) || scan_period <= 0)
        throw std::invalid_argument("scan_period must be positive");
    auto ring = std::find_if(msg->fields.begin(), msg->fields.end(),
                            [](const auto &f) { return f.name == "ring"; });
    if (ring == msg->fields.end() || ring->datatype != sensor_msgs::msg::PointField::UINT16)
        throw std::invalid_argument("Untimed Velodyne requires uint16 ring");
    pcl::PointCloud<VelodyneUntimedPointType> points;
    pcl::fromROSMsg(*msg, points);
    LiDAR lidar;
    lidar.header.timestamp = rclcpp::Time(msg->header.stamp).seconds() -
                             (stamp_at_end ? scan_period : 0.0);
    lidar.header.frame_id = msg->header.frame_id;
    struct RingPhase { bool seen = false; double yaw = 0, phase = 0; };
    std::unordered_map<uint16_t, RingPhase> rings;
    double delta_sum = 0;
    for (size_t i = 0; i < std::min(points.size(), size_t(2048)); ++i) {
        const auto &p = points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x*p.x+p.y*p.y < 1e-12) continue;
        const double yaw = std::atan2(p.y, p.x);
        auto &r = rings[p.ring];
        if (r.seen) delta_sum += std::atan2(std::sin(yaw-r.yaw), std::cos(yaw-r.yaw));
        r.seen = true; r.yaw = yaw;
    }
    if (std::abs(delta_sum) < 1e-8) return lidar;
    const double direction = delta_sum > 0 ? 1.0 : -1.0;
    const double two_pi = 2.0 * std::acos(-1.0);
    rings.clear();
    lidar.points.reserve(points.size() / point_filter_num + 1);
    for (size_t i = 0; i < points.size(); ++i) {
        const auto &p = points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            p.x*p.x+p.y*p.y < 1e-12) continue;
        const double yaw = std::atan2(p.y, p.x);
        auto &r = rings[p.ring];
        if (r.seen) r.phase += direction * std::atan2(std::sin(yaw-r.yaw), std::cos(yaw-r.yaw));
        r.seen = true; r.yaw = yaw;
        const double time = std::max(0.0, r.phase) / two_pi * scan_period;
        if (i % point_filter_num || r.phase < -1e-4 || time > 1.1 * scan_period ||
            p.x*p.x+p.y*p.y+p.z*p.z <= min_range*min_range) continue;
        CustomPointType point;
        point.x = p.x; point.y = p.y; point.z = p.z;
        point.intensity = std::isfinite(p.intensity) ? p.intensity : 0.f;
        point.timestamp = time;
        lidar.points.push_back(point);
    }
    std::sort(lidar.points.begin(), lidar.points.end(),
              [](const auto &a, const auto &b) { return a.timestamp < b.timestamp; });
    return lidar;
}

// Normalize relative times before synchronization, preserving header + time.
// narrowwide stamps scans near their end, with time approximately [-0.1, 0.0013].
inline LiDAR convertVelodyneMessage(const sensor_msgs::msg::PointCloud2::SharedPtr &msg,
                                    double min_range, int point_filter_num = 1,
                                    double scan_period = 0.1, bool stamp_at_end = false) {
    if (point_filter_num < 1) throw std::invalid_argument("point_filter_num must be positive");
    for (const auto *name : {"x", "y", "z", "intensity"}) {
        auto field = std::find_if(msg->fields.begin(), msg->fields.end(),
                                 [name](const auto &f) { return f.name == name; });
        if (field == msg->fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32)
            throw std::invalid_argument(std::string("Velodyne requires float32 field: ") + name);
    }
    auto time_field = std::find_if(msg->fields.begin(), msg->fields.end(),
                                   [](const auto &f) { return f.name == "time"; });
    if (time_field == msg->fields.end()) {
        if (std::any_of(msg->fields.begin(), msg->fields.end(), [](const auto &f) { return f.name == "t"; }))
            throw std::invalid_argument("Ouster t field requires lidar_type=ouster");
        return convertUntimedVelodyneMessage(msg, min_range, point_filter_num, scan_period, stamp_at_end);
    }
    if (time_field->datatype != sensor_msgs::msg::PointField::FLOAT32)
        throw std::invalid_argument("Velodyne time must be float32 seconds");
    LiDAR lidar;
    lidar.header.timestamp = rclcpp::Time(msg->header.stamp).seconds();
    lidar.header.frame_id = msg->header.frame_id;
    pcl::PointCloud<VelodynePointType> points;
    pcl::fromROSMsg(*msg, points);
    lidar.points.reserve(points.size());
    for (size_t i = 0; i < points.size(); i += point_filter_num) {
        const auto &p = points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(p.time) || std::abs(p.time) > 0.11 ||
            p.x * p.x + p.y * p.y + p.z * p.z <= min_range * min_range) continue;
        CustomPointType point;
        point.x = p.x; point.y = p.y; point.z = p.z;
        point.intensity = std::isfinite(p.intensity) ? p.intensity : 0.f;
        point.timestamp = static_cast<double>(p.time);
        lidar.points.push_back(point);
    }
    if (lidar.points.empty()) return lidar;
    std::sort(lidar.points.begin(), lidar.points.end(),
              [](const auto &a, const auto &b) { return a.timestamp < b.timestamp; });
    const double first_offset = lidar.points.front().timestamp;
    lidar.header.timestamp += first_offset;
    for (auto &point : lidar.points) point.timestamp -= first_offset;
    return lidar;
}

inline void convertStateToROSOdomMsg(const se3_lio::State &_state,
                                     nav_msgs::msg::Odometry &_odom_msg) {
    Eigen::Quaterniond q(_state.rot());
    _odom_msg.pose.pose.position.x = _state.pos()(0);
    _odom_msg.pose.pose.position.y = _state.pos()(1);
    _odom_msg.pose.pose.position.z = _state.pos()(2);
    _odom_msg.pose.pose.orientation.x = q.x();
    _odom_msg.pose.pose.orientation.y = q.y();
    _odom_msg.pose.pose.orientation.z = q.z();
    _odom_msg.pose.pose.orientation.w = q.w();

    // SE3-LIO uses body-local right perturbations. ROS expects position and
    // infinitesimal fixed-axis rotations expressed in the odometry frame.
    Eigen::Matrix<double, 6, 6> to_odom_axes = Eigen::Matrix<double, 6, 6>::Zero();
    to_odom_axes.topLeftCorner<3, 3>() = _state.rot();
    to_odom_axes.bottomRightCorner<3, 3>() = _state.rot();
    const Eigen::Matrix<double, 6, 6> cov = to_odom_axes * _state.pose_cov() * to_odom_axes.transpose();
    Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> ros_cov(_odom_msg.pose.covariance.data());
    if (cov.allFinite()) {
        ros_cov = 0.5 * (cov + cov.transpose());
    } else {
        ros_cov.setZero();  // RPGO treats an all-zero matrix as unavailable.
    }
}

inline void convertStateToROSPoseStampedMsg(const se3_lio::State &_state,
                                            geometry_msgs::msg::PoseStamped &_pose_msg) {
    Eigen::Quaterniond q(_state.rot());
    _pose_msg.pose.position.x = _state.pos()(0);
    _pose_msg.pose.position.y = _state.pos()(1);
    _pose_msg.pose.position.z = _state.pos()(2);
    _pose_msg.pose.orientation.x = q.x();
    _pose_msg.pose.orientation.y = q.y();
    _pose_msg.pose.orientation.z = q.z();
    _pose_msg.pose.orientation.w = q.w();
};

inline void convertStateToROSTFMsg(const se3_lio::State &_state,
                                   geometry_msgs::msg::TransformStamped &_tf_msg) {
    Eigen::Quaterniond q(_state.rot());
    _tf_msg.transform.translation.x = _state.pos()(0);
    _tf_msg.transform.translation.y = _state.pos()(1);
    _tf_msg.transform.translation.z = _state.pos()(2);
    _tf_msg.transform.rotation.x = q.x();
    _tf_msg.transform.rotation.y = q.y();
    _tf_msg.transform.rotation.z = q.z();
    _tf_msg.transform.rotation.w = q.w();
};

}  // namespace se3_lio::ros2_node
