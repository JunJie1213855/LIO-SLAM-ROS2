#ifndef DYN_OBJ_CLUS_H
#define DYN_OBJ_CLUS_H

#include "ros2_utils.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/Eigenvalues>
#include <unordered_map>
#include <unordered_set>
#include <cluster_predict/DBSCAN_kdtree.h>
#include <cluster_predict/KM_assignment.h>
#include <cluster_predict/EA_disk.h>
#include <cluster_predict/voxel_cluster.h>

typedef pcl::PointXYZINormal PointType;
typedef std::vector<pcl::PointCloud<PointType>> VoxelMap;
// #define Grid_size_1d    3
// #define Grid_size       27  //Grid_size_1d ^ 3
#define HASH_length     10000
// #define Voxel_revolusion   0.3

struct bbox_t
{
    std::vector<std::vector<int>>                                   Point_indices;
    std::vector<pcl::PointCloud<PointType>>                         Point_cloud;
    pcl::PointCloud<PointType>::Ptr                                 Points;
    std::vector<geometry_msgs::msg::PoseWithCovarianceStamped>           Center;
    std::vector<pcl::PointCloud<PointType>>                         Ground_points;
    std::vector<pcl::PointCloud<PointType>>                         true_ground;
    std::vector<std::unordered_set<int>>                          Ground_voxels_set;
    std::vector<std::vector<int>>                                 Ground_voxels_vec;
    std::vector<Eigen::Vector3f>                                    OOBB_Min_point;
    std::vector<Eigen::Vector3f>                                    OOBB_Max_point;
    std::vector<Eigen::Matrix3f>                                    OOBB_R;
    std::vector<int>                                                umap_points_num;
    // std::vector<Eigen::Vector3f>                                    Ground_norm;

    void reset()
    {
      Point_indices.clear();
      Point_cloud.clear();
      Center.clear();
      Ground_points.clear();
      true_ground.clear();
      Ground_voxels_set.clear();
      Ground_voxels_vec.clear();
      OOBB_Min_point.clear();
      OOBB_Max_point.clear();
      OOBB_R.clear();
      // std::vector<std::vector<int>>().swap(Point_indices);
      // std::vector<pcl::PointCloud<PointType>>().swap(Point_cloud);
      // std::vector<geometry_msgs::msg::PoseWithCovarianceStamped>().swap(Center);
      // std::vector<pcl::PointCloud<PointType>>().swap(Ground_points);
      // std::vector<pcl::PointCloud<PointType>>().swap(true_ground);
      // std::vector<std::unordered_set<VOXEL>>().swap(Ground_voxels_set);
      // std::vector<std::vector<VOXEL>>().swap(Ground_voxels_vec);
      // std::vector<Eigen::Vector3f>().swap(OOBB_Min_point);
      // std::vector<Eigen::Vector3f>().swap(OOBB_Max_point);
      // std::vector<Eigen::Matrix3f>().swap(OOBB_R);
    }
};

class DynObjCluster {
public:
    int nn_points_size = 3;
    float nn_points_radius = 0.6f;
    int min_cluster_size = 8;
    int max_cluster_size = 25000;
    int cluster_extend_pixel = 2;
    int cluster_min_pixel_number = 4;
    float Voxel_revolusion = 0.3f;
    int time_ind =0;
    double time_total = 0.0, time_total_average =0.0;
    int cur_frame = 0;
    float thrustable_thresold = 0.3f;
    std::string out_file = "";
    bool debug_en{false};
    std_msgs::msg::Header header;
    Eigen::Matrix3d odom_rot;
    Eigen::Vector3d odom_pos;
    std::vector<Point_Cloud>  umap;
    std::vector<Point_Cloud>  umap_ground;
    std::vector<Point_Cloud>  umap_insidebox;
    int GridMapsize;
    int GridMapedgesize_xy;
    int GridMapedgesize_z;
    Eigen::Vector3f xyz_origin;
    Eigen::Vector3f maprange;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_dyn_extend;

    DynObjCluster(){};
    ~DynObjCluster(){};

    void SetParam(rclcpp::Node::SharedPtr & nh);
    void Init(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub_pcl_dyn_extend_in, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr &cluster_vis_high_in, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub_ground_points_in);
    void Clusterprocess(std::vector<int> &dyn_tag, pcl::PointCloud<PointType> event_point, const pcl::PointCloud<PointType> &raw_point, const std_msgs::msg::Header &header_in, const Eigen::Matrix3d odom_rot_in, const Eigen::Vector3d odom_pos_in);
    void ClusterAndTrack(std::vector<int> &dyn_tag, pcl::PointCloud<PointType>::Ptr &points_in, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_in_msg, std_msgs::msg::Header header_in,
                    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_out_msg, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cluster_vis, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr predict_path, bbox_t &bbox, double delta,\
                    const pcl::PointCloud<PointType> &raw_point);
    void GetClusterResult(pcl::PointCloud<PointType>::Ptr points_in, std::vector<pcl::PointIndices> &cluster_indices);
    void GetClusterResult_voxel(pcl::PointCloud<PointType>::Ptr points_in, std::vector<Point_Cloud> &umap_in, std::vector<std::vector<int>> &voxel_clusters, std::unordered_set<int> &used_map_set);
    void PubClusterResult_voxel(std::vector<int> &dyn_tag, std_msgs::msg::Header current_header, bbox_t &bbox, double delta,\
                      std::vector<std::vector<int>> &voxel_clusters, const pcl::PointCloud<PointType> &raw_point, std::unordered_set<int> &used_map_set);
    bool ground_estimate(const pcl::PointCloud<PointType> &ground_pcl, const Eigen::Vector3f &world_z, Eigen::Vector3f &ground_norm, Eigen::Vector4f &ground_plane, pcl::PointCloud<PointType> &true_ground, std::unordered_set<int> &extend_pixels);
    void ground_remove(const Eigen::Vector4f &ground_plane, pcl::PointCloud<PointType> &cluster_pcl, std::vector<int> &cluster_pcl_ind, std::vector<int> &dyn_tag, pcl::PointCloud<PointType> &true_ground, std::vector<Point_Cloud> &umap);
    void isolate_remove(pcl::PointCloud<PointType> &cluster_pcl, std::vector<int> &cluster_pcl_ind, std::vector<int> &dyn_tag);
    void oobb_estimate(const VoxelMap &vmap, const pcl::PointCloud<PointType> &points, Eigen::Vector3f &min_point_obj,\
                       Eigen::Vector3f &max_point_obj, Eigen::Matrix3f &R, const Eigen::Vector3f ground_norm);
    void event_extend(const Eigen::Matrix3f &R, bool ground_detect, bbox_t &bbox, std::vector<int> &dyn_tag, const int &bbox_index);
    bool esti_plane(Eigen::Vector4f &pca_result, const pcl::PointCloud<PointType> &point);
    void Publish();
    void XYZExtract(const int &position, Eigen::Vector3f &xyz);
    

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_before_low;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_before_high;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_after_low;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_after_high;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_points;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_project;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cluster_vis_low;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cluster_vis_high;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obs_pos_low;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obs_pos_high;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr predict_path_low;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr predict_path_high;
    // bbox_t bbox_low;
    // bbox_t bbox_high;
};


#endif