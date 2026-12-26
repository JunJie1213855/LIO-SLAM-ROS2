#include "freedom/freenode.h"

#include <functional>
#include <tf2/exceptions.h>

namespace freedom{
FreeNode::FreeNode() : rclcpp::Node("freedom")
{
    // 获取ros参数与FreeDOM参数以及visualizer的参数
    FreeDOM::Config map_config;
    Visualizer::Config vis_config;
    get_params(map_config,vis_config);

    // 设置FreeDOM与visualizer的config
    static_map.set_params(map_config);
    if(enable_visualization) visualizer.set_params(vis_config,*this);

    // 设置可视化回调
    if(enable_visualization)
    {
        static_map.set_scan_removal_callback([&](const ScanMap& scan){
            visualizer.visualize_scan_removal_result(scan);});
        
        if(enable_raycast_enhancement)
            static_map.set_raycast_enhancement_callback([&](const DepthImage& image){
                visualizer.visualize_raycast_enhancement_result(image);});

        static_map.set_map_removal_callback([&](const MRMap& map){
            visualizer.visualize_map_removal_result(map);});
    }

    // 设置tf与订阅；建图回调在单线程executor中串行执行
    tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
    pointcloud_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        pointcloud_topic, rclcpp::QoS(100),
        std::bind(&FreeNode::pointcloud_callback, this, std::placeholders::_1));
    save_map_sub = this->create_subscription<std_msgs::msg::Empty>(
        save_map_topic, rclcpp::QoS(10),
        std::bind(&FreeNode::save_map_callback, this, std::placeholders::_1));
}

void FreeNode::get_params(FreeDOM::Config& map_config,Visualizer::Config& vis_config)
{   
    Param param(*this);

    // 获取ros params
    param.getParam<std::string>("pointcloud_topic",pointcloud_topic);
    param.getParam<std::string>("map_tf_frame",map_tf_frame);
    param.getParam<std::string>("sensor_tf_frame",sensor_tf_frame);
    param.getParam<std::string>("save_map_topic",save_map_topic);
    param.getParam<std::string>("save_map_path",save_map_path);
    param.getParam<bool>("enable_visualization",enable_visualization,true);
    param.getParam<bool>("raycast_enhancement.enable_raycast_enhancement",enable_raycast_enhancement,false);

    // 获取FreeDOM params
    param.getParam<double>("sensor.min_range",map_config.sensor_min_range,0.0);
    param.getParam<double>("sensor.max_range",map_config.sensor_max_range,50.0);
    param.getParam<double>("sensor.min_z",map_config.sensor_min_z,-20.0);
    param.getParam<double>("sensor.max_z",map_config.sensor_max_z,20.0);

    int voxel_depth,block_depth;
    param.getParam<double>("map.sub_voxel_size",map_config.sub_voxel_size,0.1);
    param.getParam<int>("map.voxel_depth",voxel_depth,2);
    param.getParam<int>("map.block_depth",block_depth,5);
    map_config.voxel_depth = voxel_depth;
    map_config.block_depth = block_depth;

    param.getParam<bool>("map.enable_local_map",map_config.enable_local_map,false);
    if(map_config.enable_local_map)
    {
        param.getParam<double>("map.local_map_range",map_config.local_map_range,100.0);
        param.getParam<double>("map.local_map_min_z",map_config.local_map_min_z,20.0);
        param.getParam<double>("map.local_map_max_z",map_config.local_map_max_z,-20.0);
    }

    param.getParam<double>("map.raycast_max_range",map_config.raycast_max_range,100.0);
    param.getParam<double>("map.raycast_min_z",map_config.raycast_min_z,20.0);
    param.getParam<double>("map.raycast_max_z",map_config.raycast_max_z,-20.0);

    int counts_to_free,counts_to_revert;
    param.getParam<int>("map.counts_to_free",counts_to_free,6);
    param.getParam<int>("map.counts_to_revert",counts_to_revert,20);
    map_config.counts_to_free = counts_to_free;
    map_config.counts_to_revert = counts_to_revert;

    int conservative_connectivity,aggressive_connectivity;
    param.getParam<int>("map.conservative_connectivity",conservative_connectivity,26);
    map_config.conservative_connectivity = conservative_connectivity;
    param.getParam<int>("map.aggressive_connectivity",aggressive_connectivity,124);
    map_config.aggressive_connectivity = aggressive_connectivity;

    param.getParam<bool>("raycast_enhancement.enable_raycast_enhancement",map_config.enable_raycast_enhancement,false);
    if(map_config.enable_raycast_enhancement)
    {
        double lidar_horizon_fov_degree,lidar_vertical_fov_upper_degree,lidar_vertical_fov_lower_degree;
        param.getParam<double>("raycast_enhancement.lidar_horizon_fov_degree",lidar_horizon_fov_degree,0.0);
        param.getParam<double>("raycast_enhancement.lidar_vertical_fov_upper_degree",lidar_vertical_fov_upper_degree,0.0);
        param.getParam<double>("raycast_enhancement.lidar_vertical_fov_lower_degree",lidar_vertical_fov_lower_degree,0.0);

        map_config.lidar_horizon_fov = lidar_horizon_fov_degree*CV_PI/180.0;
        map_config.lidar_vertical_fov_upper = lidar_vertical_fov_upper_degree*CV_PI/180.0;
        map_config.lidar_vertical_fov_lower = lidar_vertical_fov_lower_degree*CV_PI/180.0;

        int depth_image_vertical_lines;
        param.getParam<int>("raycast_enhancement.depth_image_vertical_lines",depth_image_vertical_lines,32);
        map_config.depth_image_vertical_lines = depth_image_vertical_lines;

        param.getParam<double>("raycast_enhancement.depth_image_min_range",map_config.depth_image_min_range,0.0);
        param.getParam<double>("raycast_enhancement.max_raycast_enhancement_range",map_config.max_raycast_enhancement_range,50.0);
        param.getParam<double>("raycast_enhancement.raycast_enhancement_depth_margin",map_config.raycast_enhancement_depth_margin,0.0);

        int inpaint_size,erosion_size;
        param.getParam<int>("raycast_enhancement.inpaint_size",inpaint_size,3);
        param.getParam<int>("raycast_enhancement.erosion_size",erosion_size,0);
        map_config.inpaint_size = inpaint_size;
        map_config.erosion_size = erosion_size;

        param.getParam<double>("raycast_enhancement.min_raycast_enhancement_area",map_config.min_raycast_enhancement_area,0.0);
        param.getParam<double>("raycast_enhancement.depth_image_top_margin",map_config.depth_image_top_margin,0.0);

        param.getParam<bool>("learn_fov",map_config.learn_fov,false);
        param.getParam<bool>("raycast_enhancement.enable_fov_mask",map_config.enable_fov_mask,false);

        if(map_config.learn_fov || map_config.enable_fov_mask)
        {   
            std::string fov_mask_path,fov_mask_name;
            param.getParam<std::string>("fov_mask_path",fov_mask_path);
            param.getParam<std::string>("raycast_enhancement.fov_mask_name",fov_mask_name);

            map_config.fov_mask_path = fov_mask_path + fov_mask_name;
        }
    }

    int num_threads;
    param.getParam<int>("num_threads",num_threads,8);
    map_config.num_threads = num_threads;

    // 获取visualizer参数
    param.getParam<std::string>("map_tf_frame",vis_config.map_tf_frame);
    param.getParam<double>("map.sub_voxel_size",vis_config.sub_voxel_size,0.1);
    param.getParam<int>("map.voxel_depth",vis_config.voxel_depth,2);
    param.getParam<int>("map.block_depth",vis_config.block_depth,5);
    param.getParam<bool>("raycast_enhancement.enable_raycast_enhancement",vis_config.enable_raycast_enhancement,false);
}

void FreeNode::pointcloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*pointcloud, cloud);
    if(cloud.points.empty())
    {
        RCLCPP_WARN_STREAM(this->get_logger(), "pointcloud empty");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "lidar_transform: pointcloud recieved,%zu points",cloud.points.size());

    geometry_msgs::msg::TransformStamped transformStamped;
    Eigen::Isometry3d transform;

    rclcpp::Time transform_time(pointcloud->header.stamp, this->get_clock()->get_clock_type());
    try{
        //等待点云时间戳对应的tf可用
        if(!tf_buffer->canTransform(map_tf_frame,sensor_tf_frame,transform_time,rclcpp::Duration::from_seconds(0.5)))
        {
            RCLCPP_WARN_STREAM(this->get_logger(), "no tf available from frame: " << map_tf_frame << "to frame: " << sensor_tf_frame << "at time: " << transform_time.seconds());
            return;
        }
        transformStamped = tf_buffer->lookupTransform(map_tf_frame,sensor_tf_frame,transform_time);
        transformfromTFToEigen(transformStamped, transform);
    }
    catch(tf2::TransformException &ex){
        RCLCPP_WARN_STREAM(this->get_logger(), ex.what());
        return;
    }

    static_map.pointcloud_integrate(cloud,transform);
}

void FreeNode::save_map_callback(const std_msgs::msg::Empty::ConstSharedPtr msg)
{
    (void)msg;
    RCLCPP_INFO(this->get_logger(), "Received save map trigger. Saving map...");
    if(static_map.save_map(save_map_path))
        RCLCPP_INFO(this->get_logger(), "Static map saved successfully to %s",save_map_path.c_str());
    else
        RCLCPP_WARN(this->get_logger(), "No static map data available yet; map not saved.");
}
}
