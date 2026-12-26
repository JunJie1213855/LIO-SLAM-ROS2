#ifndef _FREEDOM_H
#define _FREEDOM_H

#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <Eigen/Eigen>
#include <future>
#include <functional>

#include "freedom/utils.h"
#include "freedom/common_types.h"
#include "freedom/mrmap.h"
#include "freedom/scanmap.h"
#include "freedom/depth_image.h"

namespace freedom{
class FreeDOM{
public:
    struct Config
    {
        double sensor_min_range = 0.0;
        double sensor_max_range = 50.0;
        double sensor_min_z = -20.0;
        double sensor_max_z = 20.0;

        double sub_voxel_size = 0.1;
        unsigned int voxel_depth = 2;
        unsigned int block_depth = 5;

        bool enable_local_map = false;
        double local_map_range = 100.0;
        double local_map_min_z = -20.0;
        double local_map_max_z = 20.0;

        double raycast_max_range = 100.0;
        double raycast_min_z = -20.0;
        double raycast_max_z = 20.0;

        unsigned int counts_to_free = 6;
        unsigned int counts_to_revert = 20;

        unsigned int conservative_connectivity = 26;
        unsigned int aggressive_connectivity = 124;

        bool enable_raycast_enhancement = false;

        double lidar_horizon_fov = 0.0;
        double lidar_vertical_fov_upper = 0.0;
        double lidar_vertical_fov_lower = 0.0;
        unsigned int depth_image_vertical_lines = 32;

        double depth_image_min_range = 0.0;
        double max_raycast_enhancement_range = 50.0;
        double raycast_enhancement_depth_margin = 0.0;

        unsigned int inpaint_size = 3;
        unsigned int erosion_size = 0;
        double min_raycast_enhancement_area = 0.0;
        double depth_image_top_margin = 0.0;

        bool learn_fov = false;
        bool enable_fov_mask = false;
        std::string fov_mask_path;

        unsigned int num_threads = 8;
    };

    FreeDOM(){}

    void set_params(const Config& config);
    void set_timer_verbose(bool verbose) { timer.set_verbose(verbose); }
    void set_scan_removal_callback(std::function<void(const ScanMap&)> callback);
    void set_raycast_enhancement_callback(std::function<void(const DepthImage&)> callback);
    void set_map_removal_callback(std::function<void(const MRMap&)> callback);

    void pointcloud_integrate(const pcl::PointCloud<pcl::PointXYZ>& cloud, const Eigen::Isometry3d& transform);
    bool save_map(const std::string save_map_path);
    bool save_dynamic_map(const std::string save_map_path);

private:
    void collect_map_points(bool select_static, pcl::PointCloud<pcl::PointXYZ>& pointcloud_point,
                            pcl::PointCloud<pcl::PointXYZ>& pointcloud_voxel) const;

    // params
    bool enable_raycast_enhancement;

    // variables
    ScanMap scan;
    DepthImage depth_image;
    MRMap map;

    unsigned int scan_seq;

    // scan-removal callback
    std::function<void(const ScanMap&)> scan_removal_callback;
    // raycast-enhancement callback
    std::function<void(const DepthImage&)> raycast_enhancement_callback;
    // map-removal callback
    std::function<void(const MRMap&)> map_removal_callback;

    Timer timer;
};
}
#endif
