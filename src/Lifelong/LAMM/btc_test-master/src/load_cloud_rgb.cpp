#include "../include/std.h"
#include "../include/std_ba.h"
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include "ros2_utils.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <fstream>
#include <sstream>

namespace {
using Pose = std::pair<Eigen::Vector3d, Eigen::Matrix3d>;

void addSessionPresentation(
        size_t session, const std::vector<Pose>& poses,
        const Eigen::Vector3d& rgb, const rclcpp::Time& stamp,
        visualization_msgs::msg::MarkerArray& markers,
        std::vector<geometry_msgs::msg::TransformStamped>& frames) {
    visualization_msgs::msg::Marker line;
    line.header.frame_id = "camera_init";
    line.header.stamp = stamp;
    line.ns = "lamm/trajectory";
    line.id = static_cast<int>(session);
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1;
    line.scale.x = 0.025;
    line.color.r = rgb.x() / 255.0;
    line.color.g = rgb.y() / 255.0;
    line.color.b = rgb.z() / 255.0;
    line.color.a = 1;
    for (const auto& pose : poses) {
        geometry_msgs::msg::Point p;
        p.x = pose.first.x(); p.y = pose.first.y(); p.z = pose.first.z();
        line.points.push_back(p);
    }
    markers.markers.push_back(line);
    for (int end = 0; end < 2; ++end) {
        const auto& pose = end ? poses.back() : poses.front();
        const Eigen::Quaterniond rotation(pose.second);
        auto point = line;
        point.ns = end ? "lamm/end" : "lamm/start";
        point.type = visualization_msgs::msg::Marker::SPHERE;
        point.points.clear();
        point.pose.position = end ? line.points.back() : line.points.front();
        point.scale.x = point.scale.y = point.scale.z = end ? 0.22 : 0.14;
        markers.markers.push_back(point);

        geometry_msgs::msg::TransformStamped tf;
        tf.header = line.header;
        tf.child_frame_id = "lamm_session_" + std::to_string(session + 1) +
                            (end ? "_end" : "_start");
        tf.transform.translation.x = pose.first.x();
        tf.transform.translation.y = pose.first.y();
        tf.transform.translation.z = pose.first.z();
        tf.transform.rotation.x = rotation.x(); tf.transform.rotation.y = rotation.y();
        tf.transform.rotation.z = rotation.z(); tf.transform.rotation.w = rotation.w();
        frames.push_back(tf);
    }
    auto label = line;
    label.ns = "lamm/session";
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.points.clear();
    label.pose.position = line.points.front();
    label.pose.position.z += 0.7;
    label.scale.z = 0.4;
    label.text = "Session " + std::to_string(session + 1) + " (" +
                 std::to_string(poses.size()) + " poses)";
    markers.markers.push_back(label);
}

int graphComponents(const std::string& directory) {
    std::ifstream input(directory + "pose_correct/multi_graph.txt");
    std::string line;
    while (std::getline(input, line)) {
        const std::string prefix = "Subgraph size: ";
        if (line.rfind(prefix, 0) == 0) {
            int count = 0;
            std::istringstream(line.substr(prefix.size())) >> count;
            return count;
        }
    }
    return 0;
}
}  // namespace

int findPoseIndexUsingTime(std::vector<double> &time_list, double &time) {
    double time_inc = 10000000000;
    int min_index = -1;
    for (size_t i = 0; i < time_list.size(); i++) {
        if (fabs(time_list[i] - time) < time_inc) {
            time_inc = fabs(time_list[i] - time);
            min_index = i;
        }
    }
    return min_index;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("load_cloud_show");
    std::string data_name = "";
    std::string setting_path = "";
//  std::string save_dir = "";

    int data_num = 2;
    std::string root_dir = "";
    std::string load_dir = "";

    std::string bag_file1 = "";
    std::string bag_file2 = "";
    std::string pose_file1 = "";
    std::string pose_file2 = "";
    std::string loop_gt_file = "";
    double icp_threshold = 0.5;
    bool calc_gt_enable = false;
    bool is_rgb = true;
    bool is_body = false;
    bool keep_alive = false;
    double display_voxel_size = 0;
    pcl::PointCloud<pcl::PointXYZRGB> all_color_cloud;

    lamm::param<int>(nh, "data_num", data_num, 2);
    lamm::param<std::string>(nh, "root_dir", root_dir, "");
    lamm::param<std::string>(nh, "load_dir", load_dir, "");
    lamm::param<std::string>(nh, "data_name", data_name, "");
    lamm::param<std::string>(nh, "setting_path", setting_path, "");
    lamm::param<std::string>(nh, "loop_gt_file", loop_gt_file, "");
    lamm::param<bool>(nh, "calc_gt_enable", calc_gt_enable, false);

    lamm::param<double>(nh, "icp_threshold", icp_threshold, 0.5);
    lamm::param<bool>(nh, "is_rgb", is_rgb, true);
    lamm::param<bool>(nh, "is_body", is_body, false);
    lamm::param<bool>(nh, "keep_alive", keep_alive, false);
    lamm::param<double>(nh, "display_voxel_size", display_voxel_size, 0.0);
    try {
        if (data_num < 1) throw std::runtime_error("data_num must be positive");
        if (!std::isfinite(display_voxel_size) || display_voxel_size < 0)
            throw std::runtime_error("display_voxel_size must be finite and nonnegative");
        lamm::directory(root_dir);
        lamm::require_file(setting_path);
        lamm::directory(load_dir);
        for (int i = 0; i < data_num; ++i) {
            lamm::require_file(load_dir + std::to_string(i) + ".txt");
            lamm::require_file(load_dir + "pose_correct/" + std::to_string(i) + ".txt");
        }
        std::filesystem::create_directories(root_dir + "pose_correct");
    } catch (const std::exception &error) {
        RCLCPP_ERROR(nh->get_logger(), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    std::string icp_string = std::to_string(icp_threshold);
    std::ofstream debug_file(root_dir + "pose_correct/display_log.txt");

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped =
            nh->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubRegisterCloud =
            nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100);
    const auto saved_qos = rclcpp::QoS(1).reliable().transient_local();
    auto map_publisher = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lamm/map", saved_qos);
    auto marker_publisher = nh->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/lamm/markers", saved_qos);
    tf2_ros::StaticTransformBroadcaster static_tf(nh);
    visualization_msgs::msg::MarkerArray presentation;
    std::vector<geometry_msgs::msg::TransformStamped> session_frames;

    rclcpp::WallRate loop(50000);
    rclcpp::WallRate late_loop(1000);

    ConfigSetting config_setting;
    load_config_setting(setting_path, config_setting);

    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> key_cloud_list;

    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> key_pose_list;

    int count = 0;
    bool is_skip_frame = false;
    bool is_build_descriptor = false;
    bool is_init_bag = false;
    Eigen::Vector3d init_translation(0, 0, 0);
    int key_frame_id = 0;
    int key_frame_last = 0;
    std::vector<int> id_inc_list;
    pcl::PointCloud<pcl::PointXYZI>::Ptr current_key_cloud(
            new pcl::PointCloud<pcl::PointXYZI>);
    std::vector<std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>>>
            pose_list_array;
    std::vector<std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>>>
            pose_correct_list_array;
    std::vector<std::vector<double>> time_list_array;
    std::vector<Eigen::Vector3d> color_list;

    color_list.push_back(Eigen::Vector3d(0, 200, 255));
    color_list.push_back(Eigen::Vector3d(255, 140, 0));
    color_list.push_back(Eigen::Vector3d(138, 226, 52));
    color_list.push_back(Eigen::Vector3d(255, 0, 0));
    color_list.push_back(Eigen::Vector3d(0, 0, 255));

    for (size_t data_id = 0; data_id < data_num && rclcpp::ok(); data_id++) {
//        getchar();
        count = 0;
        id_inc_list.push_back(key_frame_id);
        key_frame_last = key_frame_id;
        std::string pose_file =
                load_dir + std::to_string(data_id) + ".txt";
        std::string pose_correct_file =
                load_dir + "pose_correct/" + std::to_string(data_id) + ".txt";
        std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_list;
        std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> pose_correct_list;
        std::vector<double> time_list;
        // path where the pcd restored
        std::string pcd_folder =
                root_dir + std::to_string(data_id) + "/";
        std::filesystem::path pcd_path(pcd_folder);
        std::filesystem::directory_iterator end_itr;
        load_evo_pose_with_time(pose_file, pose_list, time_list);
        load_evo_pose_with_time(pose_correct_file, pose_correct_list, time_list);
        if (pose_list.empty() || pose_list.size() != pose_correct_list.size()) {
            RCLCPP_ERROR(nh->get_logger(), "Original and corrected pose counts must match and be nonzero");
            rclcpp::shutdown();
            return 1;
        }
        pose_list_array.push_back(pose_list);
        pose_correct_list_array.push_back(pose_correct_list);
        time_list_array.push_back(time_list);
        addSessionPresentation(data_id, pose_correct_list,
                               color_list[data_id % color_list.size()], nh->now(),
                               presentation, session_frames);
        std::string print_msg = "Sucessfully load pose file:" + pose_file +
                                ". pose size:" + std::to_string(time_list.size());
        RCLCPP_INFO_STREAM(nh->get_logger(), print_msg.c_str());
        debug_file << "[Data id]: " << data_id << ", key frame id:" << key_frame_id
                   << std::endl;

        for (int my_index = 1; my_index <= pose_list_array[data_id].size() && rclcpp::ok(); my_index++) {
            std::string pcd_file = root_dir + std::to_string(data_id) + "/" + std::to_string(my_index) + ".pcd";
            debug_file << pcd_file << std::endl;

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZRGB>);
            int read_result;
            if (is_rgb) {
                read_result = pcl::io::loadPCDFile<pcl::PointXYZRGB>(pcd_file, *cloud_ptr);
            } else {
                // XYZ/XYZI scans have no RGB field. Read only geometry; the
                // display color is assigned per session below.
                pcl::PointCloud<pcl::PointXYZ> xyz_cloud;
                read_result = pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file, xyz_cloud);
                if (read_result == 0) {
                    pcl::copyPointCloud(xyz_cloud, *cloud_ptr);
                }
            }
            if (read_result < 0) {
                PCL_ERROR("Failed to read PCD file: %s\n", pcd_file.c_str());
                continue;
            }

            if (cloud_ptr != NULL) {
                if (count == 0) {
                    if (!is_skip_frame) {
                        current_key_cloud->clear();
                    }
                }
                double laser_time = 0;
                pcl::PointCloud<pcl::PointXYZRGB> pcl_cloud;
                pcl::copyPointCloud(*cloud_ptr, pcl_cloud);
                int pose_index = my_index - 1;
//              my_index = my_index + 4;
                RCLCPP_DEBUG(nh->get_logger(), "Session %zu frame %d", data_id, my_index);
                is_skip_frame = false;
                Eigen::Vector3d translation = pose_list[pose_index].first;
                Eigen::Matrix3d rotation = pose_list[pose_index].second;
                Eigen::Quaterniond q(rotation);

                nav_msgs::msg::Odometry odom;
                odom.header.frame_id = "camera_init";
                odom.pose.pose.position.x = translation[0];
                odom.pose.pose.position.y = translation[1];
                odom.pose.pose.position.z = translation[2];
                odom.pose.pose.orientation.w = q.w();
                odom.pose.pose.orientation.x = q.x();
                odom.pose.pose.orientation.y = q.y();
                odom.pose.pose.orientation.z = q.z();
//              pubOdomAftMapped->publish(odom);
//              loop.sleep();

                debug_file << pose_index << " "
                           << odom.pose.pose.position.x << " "
                           << odom.pose.pose.position.y << " "
                           << odom.pose.pose.position.z << " "
                           << odom.pose.pose.orientation.x << " "
                           << odom.pose.pose.orientation.y << " "
                           << odom.pose.pose.orientation.z << " "
                           << odom.pose.pose.orientation.w << std::endl;

                Eigen::Vector3d translation_correct = pose_correct_list[pose_index].first;
                Eigen::Matrix3d rotation_correct = pose_correct_list[pose_index].second;
                Eigen::Quaterniond q_correct(rotation_correct);

                nav_msgs::msg::Odometry odom_correct;
                odom_correct.header.frame_id = "camera_init";
                odom_correct.header.stamp = nh->now();
                odom_correct.child_frame_id = "lamm_session_" + std::to_string(data_id + 1);
                odom_correct.pose.pose.position.x = translation_correct[0];
                odom_correct.pose.pose.position.y = translation_correct[1];
                odom_correct.pose.pose.position.z = translation_correct[2];
                odom_correct.pose.pose.orientation.w = q_correct.w();
                odom_correct.pose.pose.orientation.x = q_correct.x();
                odom_correct.pose.pose.orientation.y = q_correct.y();
                odom_correct.pose.pose.orientation.z = q_correct.z();
                pubOdomAftMapped->publish(odom_correct);
                loop.sleep();

                pcl::PointCloud<pcl::PointXYZRGB>::Ptr register_cloud(
                        new pcl::PointCloud<pcl::PointXYZRGB>);
                for (size_t i = 0; i < pcl_cloud.size(); i++) {
                    Eigen::Vector3d pv(pcl_cloud.points[i].x, pcl_cloud.points[i].y,
                                       pcl_cloud.points[i].z);
//                  if (pv.norm() > 100) {
//                      continue;
//                  }
                    pv = config_setting.rot_lidar_to_vehicle_ * pv +
                         config_setting.t_lidar_to_vehicle_;
                    if (!is_body) {
                        pv = rotation.inverse() * (pv - translation);
                    }
                    pv = rotation_correct * pv + translation_correct;
                    pcl::PointXYZRGB pi = pcl_cloud.points[i];
                    pi.x = pv[0];
                    pi.y = pv[1];
                    pi.z = pv[2];
                    register_cloud->push_back(pi);
                }
                if (display_voxel_size > 0) {
                    // Bound dense-dataset display growth before accumulation.
                    // Pose estimation and trajectory output are unchanged.
                    pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
                    voxel.setInputCloud(register_cloud);
                    const float leaf = static_cast<float>(display_voxel_size);
                    voxel.setLeafSize(leaf, leaf, leaf);
                    pcl::PointCloud<pcl::PointXYZRGB> reduced;
                    voxel.filter(reduced);
                    *register_cloud = std::move(reduced);
                }
                pcl::PointCloud<pcl::PointXYZRGB> color_cloud;
                for (size_t i = 0; i < register_cloud->size(); i += 2) {
                    pcl::PointXYZRGB pi;
                    pi.x = register_cloud->points[i].x;
                    pi.y = register_cloud->points[i].y;
                    pi.z = register_cloud->points[i].z;
                    if (is_rgb) {
                        pi.r = register_cloud->points[i].r;
                        pi.g = register_cloud->points[i].g;
                        pi.b = register_cloud->points[i].b;
                    } else {
                        const auto& color = color_list[data_id % color_list.size()];
                        pi.r = color[0];
                        pi.g = color[1];
                        pi.b = color[2];
                    }
//                  std::cout << " pi.r " << pi.r << " pi.g " << pi.g << " pi.b " << pi.b << std::endl;
                    if (is_rgb) {
                        if (pi.r != 0 && pi.g != 0 && pi.b != 0) {
                            color_cloud.push_back(pi);
                        }
                    } else {
                        color_cloud.push_back(pi);
                    }
                }
                sensor_msgs::msg::PointCloud2 pub_cloud;
                pcl::toROSMsg(color_cloud, pub_cloud);
                pub_cloud.header.frame_id = "camera_init";
                pubRegisterCloud->publish(pub_cloud);
//                pubRegisterCloud->publish(pub_cloud);
                all_color_cloud += color_cloud;
                late_loop.sleep();
            }
        }
    }
    //save point cloud
    std::string save_pcd_file = root_dir + "result.pcd";
    if (all_color_cloud.empty() ||
        pcl::io::savePCDFileBinary(save_pcd_file, all_color_cloud) < 0) {
        RCLCPP_ERROR(nh->get_logger(), "No map points or failed to save %s", save_pcd_file.c_str());
        rclcpp::shutdown();
        return 1;
    }
    sensor_msgs::msg::PointCloud2 complete_map;
    pcl::toROSMsg(all_color_cloud, complete_map);
    complete_map.header.frame_id = "camera_init";
    complete_map.header.stamp = nh->now();

    const int components = graphComponents(load_dir);
    if (components > 1) {
        RCLCPP_WARN(nh->get_logger(),
                    "UNALIGNED: %d disconnected session graphs; display is not proof of alignment",
                    components);
        visualization_msgs::msg::Marker status;
        status.header = complete_map.header;
        status.ns = "lamm/status";
        status.id = 0;
        status.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        status.action = visualization_msgs::msg::Marker::ADD;
        status.pose.orientation.w = 1;
        status.pose.position = presentation.markers.front().points.front();
        status.pose.position.z += 2;
        status.scale.z = 0.5;
        status.color.r = 1; status.color.g = 0.2; status.color.b = 0.2; status.color.a = 1;
        status.text = "UNALIGNED: " + std::to_string(components) + " disconnected groups";
        presentation.markers.push_back(status);
    }
    static_tf.sendTransform(session_frames);
    map_publisher->publish(complete_map);
    marker_publisher->publish(presentation);
    RCLCPP_INFO(nh->get_logger(), "Published complete map: %zu points, %d sessions; saved %s",
                all_color_cloud.size(), data_num, save_pcd_file.c_str());
    if (keep_alive) {
        RCLCPP_INFO(nh->get_logger(), "Keeping complete map, trajectories and start/end TF available until shutdown");
        rclcpp::spin(nh);
    }
    rclcpp::shutdown();
    return 0;
}
