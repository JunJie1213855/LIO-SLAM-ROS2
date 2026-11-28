#include "removert/RosParamServer.h"


RosParamServer::RosParamServer(const rclcpp::Node::SharedPtr & node)
: nh(node)
{
    isScanFileKITTIFormat_ = parameter<bool>("isScanFileKITTIFormat", true);

    rimg_color_min_ = static_cast<float>(parameter<double>("rimg_color_min", 0.0));
    rimg_color_max_ = static_cast<float>(parameter<double>("rimg_color_max", 10.0));
    kRangeColorAxis = std::pair<float, float> {rimg_color_min_, rimg_color_max_}; // meter
    kRangeColorAxisForDiff = std::pair<float, float>{0.0, 0.5}; // meter 

    // fov 
    kVFOV = static_cast<float>(parameter<double>("sequence_vfov", 50.0));
    kHFOV = static_cast<float>(parameter<double>("sequence_hfov", 360.0));
    kFOV = std::pair<float, float>(kVFOV, kHFOV);

    // resolution 
    const auto remove_resolution_list_values = parameter<std::vector<double>>("remove_resolution_list", {});
    remove_resolution_list_.assign(remove_resolution_list_values.begin(), remove_resolution_list_values.end());
    const auto revert_resolution_list_values = parameter<std::vector<double>>("revert_resolution_list", {});
    revert_resolution_list_.assign(revert_resolution_list_values.begin(), revert_resolution_list_values.end());

    // knn 
    kNumKnnPointsToCompare = parameter<int>("num_nn_points_within", 3);                 // using higher, more strict static
    kScanKnnAndMapKnnAvgDiffThreshold = static_cast<float>(parameter<double>("dist_nn_points_within", 0.1)); // using smaller, more strict static

    // sequcne system info 
    kVecExtrinsicLiDARtoPoseBase = parameter<std::vector<double>>("ExtrinsicLiDARtoPoseBase", {1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.});
    if (kVecExtrinsicLiDARtoPoseBase.size() != 16)
        throw std::invalid_argument("ExtrinsicLiDARtoPoseBase must contain 16 numbers");
    kSE3MatExtrinsicLiDARtoPoseBase = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(kVecExtrinsicLiDARtoPoseBase.data(), 4, 4);
    kSE3MatExtrinsicPoseBasetoLiDAR = kSE3MatExtrinsicLiDARtoPoseBase.inverse();

    // config: point cloud pre-processing
    kDownsampleVoxelSize = static_cast<float>(parameter<double>("downsample_voxel_size", 0.05));

    // sessions' paths 
    central_sess_scan_dir_ = parameter<std::string>("central_sess_scan_dir", "/use/your/directory/having/*.bin");
    central_sess_pose_path_ = parameter<std::string>("central_sess_pose_path", "/use/your/path/having/pose.txt");
    query_sess_scan_dir_ = parameter<std::string>("query_sess_scan_dir", "/use/your/directory/having/*.bin");
    query_sess_pose_path_ = parameter<std::string>("query_sess_pose_path", "/use/your/path/having/pose.txt");


    // target scan index range (used in Removert.cpp)
    start_idx_ = parameter<int>("start_idx", 1);
    end_idx_ = parameter<int>("end_idx", 100);

    use_keyframe_gap_ = parameter<bool>("use_keyframe_gap", true);
    use_keyframe_meter_ = parameter<bool>("use_keyframe_meter", false);
    keyframe_gap_ = parameter<int>("keyframe_gap", 10);
    keyframe_gap_meter_ = static_cast<float>(parameter<double>("keyframe_meter", 2.0));

    repeat_removert_iter_ = parameter<int>("repeat_removert_iter", 1);

    // faster
    kNumOmpCores = parameter<int>("num_omp_cores", 4);

    // save info
    kFlagSaveMapPointcloud = parameter<bool>("saveMapPCD", false);
    kFlagSaveCleanScans = parameter<bool>("saveCleanScansPCD", false);
    save_pcd_directory_ = parameter<std::string>("save_pcd_directory", "/");


    if (save_pcd_directory_.empty())
        throw std::invalid_argument("save_pcd_directory must not be empty");
    if (keyframe_gap_ <= 0 || kNumOmpCores <= 0 || start_idx_ < 0 || end_idx_ < start_idx_)
        throw std::invalid_argument("Invalid keyframe gap, thread count or scan index range");
    if (remove_resolution_list_.empty() || revert_resolution_list_.empty())
        throw std::invalid_argument("Resolution lists must not be empty");
    for (float value : remove_resolution_list_)
        if (value <= 0) throw std::invalid_argument("Remove resolutions must be positive");
    for (float value : revert_resolution_list_)
        if (value <= 0) throw std::invalid_argument("Revert resolutions must be positive");
} // ctor RosParamServer

