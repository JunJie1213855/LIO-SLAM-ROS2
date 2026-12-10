#include "ltslam/Session.h"

Session::Session()
{

}

Session::Session(int _idx, std::string _name, std::string _session_dir_path, bool _is_base_session)
    : index_(_idx), name_(_name), session_dir_path_(_session_dir_path), is_base_session_(_is_base_session)
{
    allocateMemory();
    
    loadSessionGraph();
    
    loadSessionScanContextDescriptors();
    loadSessionKeyframePointclouds();

    if (cloudKeyFrames.size() != nodes_.size())
        throw std::runtime_error("Point cloud count must match pose graph node count");
    const float kICPFilterSize = 0.3; // TODO move to yaml 
    downSizeFilterICP.setLeafSize(kICPFilterSize, kICPFilterSize, kICPFilterSize);

} // ctor


void Session::allocateMemory()
{
    cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());
}


void Session::initKeyPoses(void)
{
    for(auto & _node_info: nodes_)
    {
        PointTypePose thisPose6D;

        int node_idx = _node_info.first;
        Node node = _node_info.second; 
        gtsam::Pose3 pose = node.initial;

        thisPose6D.x = pose.translation().x();
        thisPose6D.y = pose.translation().y();
        thisPose6D.z = pose.translation().z();
        thisPose6D.intensity = node_idx; // TODO
        thisPose6D.roll  = pose.rotation().roll();
        thisPose6D.pitch = pose.rotation().pitch();
        thisPose6D.yaw   = pose.rotation().yaw();
        thisPose6D.time = 0.0; // TODO

        cloudKeyPoses6D->push_back(thisPose6D);    
    }

} // initKeyPoses


void Session::updateKeyPoses(const gtsam::ISAM2 * _isam, const gtsam::Pose3& _anchor_transform)
{
    using gtsam::Pose3;

    gtsam::Values isamCurrentEstimate = _isam->calculateEstimate();

    int numPoses = cloudKeyFrames.size();
    for (int node_idx_in_sess = 0; node_idx_in_sess < numPoses; ++node_idx_in_sess)
    {
        int node_idx_in_global = genGlobalNodeIdx(index_, node_idx_in_sess);
        // cout << "update the session " << index_ << "'s node: " << node_idx_in_sess << " (global idx: " << node_idx_in_global << ")" << endl;

        gtsam::Pose3 pose_self_coord = isamCurrentEstimate.at<Pose3>(node_idx_in_global);
        gtsam::Pose3 pose_central_coord = _anchor_transform * pose_self_coord;

        cloudKeyPoses6D->points[node_idx_in_sess].x = pose_central_coord.translation().x();
        cloudKeyPoses6D->points[node_idx_in_sess].y = pose_central_coord.translation().y();
        cloudKeyPoses6D->points[node_idx_in_sess].z = pose_central_coord.translation().z();
        cloudKeyPoses6D->points[node_idx_in_sess].roll  = pose_central_coord.rotation().roll();
        cloudKeyPoses6D->points[node_idx_in_sess].pitch = pose_central_coord.rotation().pitch();
        cloudKeyPoses6D->points[node_idx_in_sess].yaw   = pose_central_coord.rotation().yaw();
    }
} // updateKeyPoses


void Session::loopFindNearKeyframesCentralCoord(
    pcl::PointCloud<PointType>::Ptr& nearKeyframes, 
    const int& key, const int& searchNum)
{
    // extract near keyframes
    nearKeyframes->clear();
    int cloudSize = cloudKeyPoses6D->size();
    for (int i = -searchNum; i <= searchNum; ++i)
    {
        int keyNear = key + i;
        if (keyNear < 0 || keyNear >= cloudSize )
            continue;
        *nearKeyframes += *transformPointCloud(cloudKeyFrames[keyNear], &cloudKeyPoses6D->points[keyNear]);
    }

    if (nearKeyframes->empty())
        return;

    // downsample near keyframes
    pcl::PointCloud<PointType>::Ptr cloud_temp(new pcl::PointCloud<PointType>());
    downSizeFilterICP.setInputCloud(nearKeyframes);
    downSizeFilterICP.filter(*cloud_temp);
    nearKeyframes->clear(); // redundant?
    *nearKeyframes = *cloud_temp;
} // loopFindNearKeyframesCentralCoord


void Session::loopFindNearKeyframesLocalCoord(
    pcl::PointCloud<PointType>::Ptr& nearKeyframes, 
    const int& key, const int& searchNum)
{
    nearKeyframes->clear();
    const int cloudSize = static_cast<int>(cloudKeyPoses6D->size());
    const Eigen::Affine3f centerFromMap = pclPointToAffine3f(cloudKeyPoses6D->points[key]).inverse();
    const int first = key - std::min(key, searchNum);
    const int last = key + std::min(cloudSize - key - 1, searchNum);
    for (int neighbor = first; neighbor <= last; ++neighbor) {
        const Eigen::Affine3f centerFromNeighbor =
            centerFromMap * pclPointToAffine3f(cloudKeyPoses6D->points[neighbor]);
        pcl::PointCloud<PointType> scan;
        pcl::transformPointCloud(*cloudKeyFrames[neighbor], scan, centerFromNeighbor);
        *nearKeyframes += scan;
    }

    if (nearKeyframes->empty())
        return;

    // downsample near keyframes
    pcl::PointCloud<PointType>::Ptr cloud_temp(new pcl::PointCloud<PointType>());
    downSizeFilterICP.setInputCloud(nearKeyframes);
    downSizeFilterICP.filter(*cloud_temp);
    nearKeyframes->clear(); // redundant?
    *nearKeyframes = *cloud_temp;
} // loopFindNearKeyframesLocalCoord


void Session::loadSessionKeyframePointclouds()
{
    std::string pcd_dir = session_dir_path_ + "/Scans/";

    // parse names (sorted)
    std::map<int, std::string> pcd_names; // for auto-sort (because scManager should register SCDs in the right node order.)
    for(auto& _pcd : fs::directory_iterator(pcd_dir)) 
    {
        std::string pcd_name = _pcd.path().filename();

        std::stringstream pcd_name_stream {pcd_name};
        std::string pcd_idx_str; 
        getline(pcd_name_stream, pcd_idx_str, ',');
        int pcd_idx = std::stoi(pcd_idx_str);
        std::string pcd_name_filepath = _pcd.path();

        pcd_names.insert(std::make_pair(pcd_idx, pcd_name_filepath));
    }    

    // load PCDs
    int num_pcd_loaded = 0;
    for (auto const& _pcd_name: pcd_names)
    {
        // cout << " load " << _pcd_name.second << endl;
        pcl::PointCloud<PointType>::Ptr thisKeyFrame(new pcl::PointCloud<PointType>());
        if (pcl::io::loadPCDFile<PointType> (_pcd_name.second, *thisKeyFrame) < 0 || thisKeyFrame->empty())
            throw std::runtime_error("Cannot load nonempty PCD: " + _pcd_name.second);
        cloudKeyFrames.push_back(thisKeyFrame);

        num_pcd_loaded++;
        if(num_pcd_loaded >= nodes_.size()) {
            break;
        }
    }
    cout << "PCDs are loaded (" << name_ << ")" << endl;
}


void Session::loadSessionScanContextDescriptors()
{
    std::string scd_dir = session_dir_path_ + "/SCs/";
    if (!fs::is_directory(scd_dir)) scd_dir = session_dir_path_ + "/SCDs/";
    
    // parse names (sorted)
    std::map<int, std::string> scd_names; // for auto-sort (because scManager should register SCDs in the right node order.)
    for(auto& _scd : fs::directory_iterator(scd_dir)) 
    {
        std::string scd_name = _scd.path().filename();

        std::stringstream scd_name_stream {scd_name};
        std::string scd_idx_str; 
        getline(scd_name_stream, scd_idx_str, ',');
        int scd_idx = std::stoi(scd_idx_str);
        std::string scd_name_filepath = _scd.path();

        scd_names.insert(std::make_pair(scd_idx, scd_name_filepath));
    }    

    // load SCDs
    int num_scd_loaded = 0;
    for (auto const& _scd_name: scd_names)
    {
        // std::cout << "load a SCD: " << _scd_name.second << endl;
        Eigen::MatrixXd scd = readSCD(_scd_name.second);
        if (scd.rows() != scManager.PC_NUM_RING || scd.cols() != scManager.PC_NUM_SECTOR)
            throw std::runtime_error("Invalid Scan Context matrix shape: " + _scd_name.second);
        scManager.saveScancontextAndKeys(scd);

        num_scd_loaded++;
        if(num_scd_loaded >= nodes_.size()) {
            break;
        }
    }
    if (num_scd_loaded != static_cast<int>(nodes_.size()))
        throw std::runtime_error("Descriptor count must match pose graph node count");
    cout << "SCDs are loaded (" << name_ << ")" << endl;

} // loadSessionScanContextDescriptors
 

void Session::loadSessionGraph() 
{
    std::string posefile_path = session_dir_path_ + "/posegraph.g2o";
    if (!fs::is_regular_file(posefile_path)) posefile_path = session_dir_path_ + "/singlesession_posegraph.g2o";

    std::ifstream posefile_handle (posefile_path);
    if (!posefile_handle) throw std::runtime_error("Cannot open pose graph: " + posefile_path);
    std::string strOneLine;
    while (getline(posefile_handle, strOneLine)) 
    {
        G2oLineInfo line_info = splitG2oFileLine(strOneLine);

        // save variables (nodes)
        if( isTwoStringSame(line_info.type, G2oLineInfo::kVertexTypeName) ) {
            Node this_node { line_info.curr_idx, gtsam::Pose3( 
                gtsam::Rot3(gtsam::Quaternion(line_info.quat[3], line_info.quat[0], line_info.quat[1], line_info.quat[2])), // xyzw to wxyz
                gtsam::Point3(line_info.trans[0], line_info.trans[1], line_info.trans[2])) }; 
            nodes_.insert(std::pair<int, Node>(line_info.curr_idx, this_node)); // giseop for multimap
        }
 
        // save edges 
        if( isTwoStringSame(line_info.type, G2oLineInfo::kEdgeTypeName) ) {
            Edge this_edge { line_info.prev_idx, line_info.curr_idx, gtsam::Pose3( 
                gtsam::Rot3(gtsam::Quaternion(line_info.quat[3], line_info.quat[0], line_info.quat[1], line_info.quat[2])), // xyzw to wxyz
                gtsam::Point3(line_info.trans[0], line_info.trans[1], line_info.trans[2])) }; 
            edges_.insert(std::pair<int, Edge>(line_info.prev_idx, this_edge)); // giseop for multimap
        }
    }
    
    if (nodes_.empty()) throw std::runtime_error("Pose graph has no nodes: " + posefile_path);
    int expected = 0;
    for (const auto & node : nodes_)
        if (node.first != expected++)
            throw std::runtime_error("Pose graph node IDs must be contiguous starting at zero");
    initKeyPoses();

    // 
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ltslam"), "\033[1;32m Session loaded: " << posefile_path << "\033[0m");
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ltslam"), "\033[1;32m - num nodes: " << nodes_.size() << "\033[0m");
} // loadSessionGraph

