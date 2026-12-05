#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <cstring>
#include <limits>
#include "ros2_conversion.h"

namespace {
using se3_lio::ros2_node::convertVelodyneMessage;

TEST(OdometryConversion, RotatesPoseCovarianceToFixedAxes) {
    se3_lio::State state;
    state.pose.topLeftCorner<3, 3>() =
        Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    state.covariance.topLeftCorner<6, 6>().diagonal() << 1, 2, 3, 4, 5, 6;
    state.covariance(0, 4) = state.covariance(4, 0) = 0.25;
    nav_msgs::msg::Odometry odom;
    se3_lio::ros2_node::convertStateToROSOdomMsg(state, odom);
    const auto &cov = odom.pose.covariance;
    EXPECT_NEAR(cov[0], 2, 1e-12);
    EXPECT_NEAR(cov[7], 1, 1e-12);
    EXPECT_NEAR(cov[21], 5, 1e-12);
    EXPECT_NEAR(cov[28], 4, 1e-12);
    EXPECT_NEAR(cov[1 * 6 + 3], -0.25, 1e-12);
    EXPECT_NEAR(cov[3 * 6 + 1], -0.25, 1e-12);
}

// Use the bag's packed, unaligned layout (22-byte stride, time at byte 18).
auto cloud(const std::vector<float> &times) {
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp.sec = 100;
    msg->header.frame_id = "velodyne";
    msg->height = 1;
    msg->width = times.size();
    msg->point_step = 22;
    msg->row_step = msg->point_step * msg->width;
    msg->data.resize(msg->row_step);
    const char *names[] = {"x", "y", "z", "intensity", "ring", "time"};
    const uint32_t offsets[] = {0, 4, 8, 12, 16, 18};
    for (int i = 0; i < 6; ++i) {
        sensor_msgs::msg::PointField f;
        f.name = names[i]; f.offset = offsets[i]; f.count = 1;
        f.datatype = i == 4 ? sensor_msgs::msg::PointField::UINT16
                            : sensor_msgs::msg::PointField::FLOAT32;
        msg->fields.push_back(f);
    }
    for (size_t i = 0; i < times.size(); ++i) {
        float x = static_cast<float>(i + 1), intensity = 5.f;
        std::memcpy(msg->data.data() + i * 22, &x, 4);
        std::memcpy(msg->data.data() + i * 22 + 12, &intensity, 4);
        std::memcpy(msg->data.data() + i * 22 + 18, &times[i], 4);
    }
    return msg;
}

TEST(VelodyneConversion, NegativeOffsetsPreserveAbsoluteTimeAndSortBeforeSync) {
    auto msg = cloud({0.0013f, -0.0995f, -0.05f});
    auto lidar = convertVelodyneMessage(msg, 0.1);
    ASSERT_EQ(lidar.points.size(), 3u);
    EXPECT_EQ(lidar.header.frame_id, "velodyne");
    EXPECT_DOUBLE_EQ(lidar.points.front().timestamp, 0.0);
    EXPECT_NEAR(lidar.header.timestamp, 100.0 + static_cast<double>(-0.0995f), 1e-12);
    EXPECT_NEAR(lidar.header.timestamp + lidar.points.back().timestamp,
                100.0 + static_cast<double>(0.0013f), 1e-12);
    EXPECT_EQ(lidar.points.front().x, 2.f);
    EXPECT_EQ(lidar.points.back().x, 1.f);
}

TEST(VelodyneConversion, RejectsInvalidSamplesAndHandlesEmptyScans) {
    auto msg = cloud({-0.1f, std::numeric_limits<float>::quiet_NaN(), 1.f, 0.f});
    float nan = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(msg->data.data() + 3 * 22, &nan, 4);
    auto lidar = convertVelodyneMessage(msg, 0.1);
    ASSERT_EQ(lidar.points.size(), 1u);
    EXPECT_TRUE(convertVelodyneMessage(msg, 100.0).points.empty());
    EXPECT_TRUE(convertVelodyneMessage(cloud({}), 0.1).points.empty());
    EXPECT_THROW(convertVelodyneMessage(msg, 0.1, 0), std::invalid_argument);
}

TEST(VelodyneConversion, RequiresSecondsFieldAndPreservesSubsampleTimes) {
    auto msg = cloud({0.f, 0.01f, 0.02f});
    auto lidar = convertVelodyneMessage(msg, 0.1, 2);
    ASSERT_EQ(lidar.points.size(), 2u);
    EXPECT_NEAR(lidar.points.back().timestamp, 0.02, 1e-8);
    msg->fields.back().name = "t";
    EXPECT_THROW(convertVelodyneMessage(msg, 0.1), std::invalid_argument);
}
TEST(VelodyneConversion, UntimedRingsReconstructBothDirectionsAcrossWrap) {
    for (double direction : {-1.0, 1.0}) {
        auto msg = cloud(std::vector<float>(8, 0.f));
        msg->fields.pop_back();  // UrbanNav has no time field.
        for (size_t i = 0; i < 8; ++i) {
            double yaw = 3.0 + direction * 0.1 * (i / 2);
            float x = 5.f * std::cos(yaw), y = 5.f * std::sin(yaw);
            uint16_t ring = i % 2;
            std::memcpy(msg->data.data()+i*22, &x, 4);
            std::memcpy(msg->data.data()+i*22+4, &y, 4);
            std::memcpy(msg->data.data()+i*22+16, &ring, 2);
        }
        auto lidar = convertVelodyneMessage(msg, 0.1);
        ASSERT_EQ(lidar.points.size(), 8u);
        EXPECT_DOUBLE_EQ(lidar.points.front().timestamp, 0.0);
        EXPECT_NEAR(lidar.points.back().timestamp, 0.3 / (2*std::acos(-1.0)) * 0.1, 1e-8);
        auto end_stamped = convertVelodyneMessage(msg, 0.1, 2, 0.1, true);
        EXPECT_DOUBLE_EQ(end_stamped.header.timestamp, 99.9);
        EXPECT_EQ(end_stamped.points.size(), 4u);
        EXPECT_NEAR(end_stamped.points.back().timestamp, lidar.points.back().timestamp, 1e-12);
        EXPECT_THROW(convertVelodyneMessage(msg, 0.1, 1, 0.0), std::invalid_argument);
    }
}

}
