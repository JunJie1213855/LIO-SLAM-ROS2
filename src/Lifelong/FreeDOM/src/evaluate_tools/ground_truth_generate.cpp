#include <Eigen/Eigen>
#include <cassert>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "lidar/point_types.h"
#include "freedom/utils.h"
#include "freedom/common_types.h"

using namespace freedom;

class GroundTruthGenerate : public rclcpp::Node
{
public:
    GroundTruthGenerate()
        : rclcpp::Node("ground_truth_generate"), tf_buffer(this->get_clock())
    {
        Param param(*this);

        param.getParam<double>("voxel_size",voxel_size,0.4);
        param.getParam<double>("min_range",min_range,2.7);
        param.getParam<double>("max_range",max_range,1000.0);
        param.getParam<std::string>("map_tf_frame",map_tf_frame,std::string(""));
        param.getParam<std::string>("sensor_tf_frame",sensor_tf_frame,std::string(""));
        param.getParam<std::string>("pointcloud_topic",pointcloud_topic,std::string(""));
        param.getParam<std::string>("save_map_topic",save_map_topic,std::string(""));
        param.getParam<std::string>("save_map_path",save_map_path,std::string(""));
        param.getParam<bool>("enable_save_frame",enable_save_frame,false);
        param.getParam<std::string>("save_frame_path",save_frame_path,std::string(""));

        min_range_squared = min_range * min_range;
        max_range_squared = max_range * max_range;

        voxel_size_half = voxel_size/2.0;
        voxel_size_inv = 1.0/voxel_size;

        // 初始化tf_listener
        tf_listener.reset(new tf2_ros::TransformListener(tf_buffer));

        pointcloud_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            pointcloud_topic, rclcpp::QoS(100),
            std::bind(&GroundTruthGenerate::pointcloud_callback, this, std::placeholders::_1));
        save_map_sub = this->create_subscription<std_msgs::msg::Empty>(
            save_map_topic, rclcpp::QoS(10),
            std::bind(&GroundTruthGenerate::save_static_map_callback, this, std::placeholders::_1));
    }

private:
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud)
    {
        //转换为PCL点云
        pcl::PointCloud<evaluate_pcl::Point>::Ptr cloud_ptr(new pcl::PointCloud<evaluate_pcl::Point>());
        pcl::fromROSMsg(*pointcloud, *cloud_ptr);
        if(cloud_ptr->points.empty())
        {
            RCLCPP_WARN(this->get_logger(), "pointcloud empty");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "lidar_transform:Pointcloud recieved,%zu points",cloud_ptr->points.size());

        try{
        //等待第一个点时刻的tf可用
        rclcpp::Time transform_time(pointcloud->header.stamp, this->get_clock()->get_clock_type());

        if(!tf_buffer.canTransform(map_tf_frame,sensor_tf_frame,transform_time,rclcpp::Duration::from_seconds(10.0)))
        {
            RCLCPP_WARN(this->get_logger(), "no tf");
            return;
        }

        geometry_msgs::msg::TransformStamped transformStamped = tf_buffer.lookupTransform(map_tf_frame,sensor_tf_frame,transform_time);

        Eigen::Isometry3d transform;
        Eigen::Vector3d point_pos_transformed;

        // 每帧保存点云
        pcl::PointCloud<pcl::PointXYZ> frame_pc;

        for(auto& point : *cloud_ptr)
        {
            assert(point.label == 9 || point.label == 251);
            Label label = static_cast<Label>(point.label);

            Eigen::Vector3d point_pos(point.x,point.y,point.z);

            transformfromTFToEigen(transformStamped,transform);
            point_pos_transformed = transform * point_pos;

            double range_squared = (point_pos_transformed - transform.translation()).squaredNorm();

            if( range_squared < min_range_squared || 
                range_squared > max_range_squared)
                continue;
            
            // 保存每帧点云
            if(enable_save_frame)
            {
                pcl::PointXYZ frame_point(point_pos_transformed.x(),point_pos_transformed.y(),point_pos_transformed.z());
                frame_pc.push_back(frame_point);
            }

            Eigen::Vector3i voxel_idx( std::floor(point_pos_transformed.x()*voxel_size_inv),
                                std::floor(point_pos_transformed.y()*voxel_size_inv),
                                std::floor(point_pos_transformed.z()*voxel_size_inv));
            
            auto it = static_voxels.find(voxel_idx);
            // voxel已经有标签，若为static则不需要处理，若为dynamic则在label为static时替换
            if(it != static_voxels.end())
            {
                if(it->second.first == LABEL_DYNAMIC && label == LABEL_STATIC)
                {
                    static_voxels[voxel_idx].first = label;
                    static_voxels[voxel_idx].second = Eigen::Vector3d(point_pos_transformed.x(),point_pos_transformed.y(),point_pos_transformed.z());
                }
            }
            // voxel还没有标签，直接填充
            else
            {
                static_voxels[voxel_idx].first = label;
                static_voxels[voxel_idx].second = Eigen::Vector3d(point_pos_transformed.x(),point_pos_transformed.y(),point_pos_transformed.z());
            }
        }

        // 保存每帧点云；ROS 2 Header 不再提供 seq，使用内部帧计数
        if(enable_save_frame)
        {
            frame_pc.sensor_origin_ = Eigen::Vector4f(transform.translation().x(), transform.translation().y(), transform.translation().z(), 1.0);
            pcl::io::savePCDFileASCII(save_frame_path + std::to_string(frame_count) + ".pcd", frame_pc);
        }

        ++frame_count;

        }
        catch(tf2::TransformException &ex){
            RCLCPP_WARN(this->get_logger(), "%s", ex.what());
            return;
        }

        return;
    }

    void save_static_map_callback(const std_msgs::msg::Empty::ConstSharedPtr msg)
    {
        (void)msg;
        pcl::PointCloud<evaluate_pcl::Point> pointcloud_point;
        pcl::PointCloud<evaluate_pcl::Point> pointcloud_voxel;
        pointcloud_point.reserve(static_voxels.size());
        pointcloud_voxel.reserve(static_voxels.size());

        for(const auto& it : static_voxels)
        {
            evaluate_pcl::Point point;
            evaluate_pcl::Point voxel_point;

            point.x = it.second.second.x();
            point.y = it.second.second.y();
            point.z = it.second.second.z();
            point.label = static_cast<std::uint16_t>(it.second.first);

            voxel_point.x = it.first.x() * voxel_size + voxel_size_half;
            voxel_point.y = it.first.y() * voxel_size + voxel_size_half;
            voxel_point.z = it.first.z() * voxel_size + voxel_size_half;
            voxel_point.label = static_cast<std::uint16_t>(it.second.first);

            pointcloud_point.push_back(point);
            pointcloud_voxel.push_back(voxel_point);
        }

        pointcloud_point.width = pointcloud_point.points.size();
        pointcloud_point.height = 1;
        pcl::io::savePCDFileASCII(save_map_path + "ground_truth_point.pcd", pointcloud_point);

        pointcloud_voxel.width = pointcloud_voxel.points.size();
        pointcloud_voxel.height = 1;
        pcl::io::savePCDFileASCII(save_map_path + "ground_truth_voxel.pcd", pointcloud_voxel);

        RCLCPP_INFO(this->get_logger(), "Static map saved at:%s",save_map_path.c_str());
    }

    unsigned int frame_count = 0;
    double voxel_size;
    double voxel_size_half;
    double voxel_size_inv;
    double min_range;
    double max_range;
    double min_range_squared;
    double max_range_squared;
    std::string map_tf_frame;
    std::string sensor_tf_frame;
    std::string pointcloud_topic;
    std::string save_map_topic;
    std::string save_map_path;
    bool enable_save_frame;
    std::string save_frame_path;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr save_map_sub;
    tf2_ros::Buffer tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;
    std::unordered_map<Eigen::Vector3i,std::pair<Label,Eigen::Vector3d>,IndexHash> static_voxels;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundTruthGenerate>());
    rclcpp::shutdown();
    return 0;
}
