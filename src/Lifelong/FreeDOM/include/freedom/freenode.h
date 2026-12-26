#ifndef _FREENODE_H
#define _FREENODE_H

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "freedom/freedom.h"
#include "freedom/visualization.h"

namespace freedom{
class FreeNode : public rclcpp::Node{
public:
    FreeNode();

    ~FreeNode() override = default;

private:
    FreeDOM static_map;

    std::string map_tf_frame;
    std::string sensor_tf_frame;

    std::string pointcloud_topic;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub;

    std::string save_map_topic;
    std::string save_map_path;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr save_map_sub;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    void get_params(FreeDOM::Config& map_config,Visualizer::Config& vis_config);
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud);
    void save_map_callback(const std_msgs::msg::Empty::ConstSharedPtr msg);

    bool enable_visualization;
    bool enable_raycast_enhancement;
    Visualizer visualizer;

    Timer timer;
};
}
#endif
