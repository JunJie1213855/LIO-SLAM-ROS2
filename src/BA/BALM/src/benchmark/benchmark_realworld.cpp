#include "tools.hpp"
#include "ros2_utils.hpp"
#include <Eigen/Eigenvalues>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/pose_array.hpp>
#include <random>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "bavoxel.hpp"
#include "session_input.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <malloc.h>

using namespace std;

template <typename T>
void pub_pl_func(T &pl, balm_ros::CloudPublisher &pub)
{
  pl.height = 1; pl.width = pl.size();
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "camera_init";
  output.header.stamp = balm_ros::node()->now();
  pub->publish(output);
}

balm_ros::CloudPublisher pub_path, pub_test, pub_show, pub_cute;

int read_pose(vector<double> &tims, PLM(3) &rots, PLV(3) &poss, string prename)
{
  string readname = prename + "alidarPose.csv";

  cout << readname << endl;
  ifstream inFile(readname);

  if(!inFile.is_open())
  {
    printf("open fail\n"); return 0;
  }

  int pose_size = 0;
  string lineStr, str;
  Eigen::Matrix4d aff;
  vector<double> nums;

  int ord = 0;
  while(getline(inFile, lineStr))
  {
    ord++;
    stringstream ss(lineStr);
    while(getline(ss, str, ','))
      nums.push_back(stod(str));

    if(ord == 4)
    {
      balm_ros::require(nums.size() == 16, "Invalid realworld pose matrix");
      for(int j=0; j<16; j++)
        aff(j) = nums[j];

      Eigen::Matrix4d affT = aff.transpose();

      rots.push_back(affT.block<3, 3>(0, 0));
      poss.push_back(affT.block<3, 1>(0, 3));
      tims.push_back(affT(3, 3));
      nums.clear();
      ord = 0;
      pose_size++;
    }
  }

  return pose_size;
}

void read_file(vector<IMUST> &x_buf, vector<pcl::PointCloud<PointType>::Ptr> &pl_fulls, string &prename,
               const ba_session::Input* session = nullptr)
{
  PLV(3) poss; PLM(3) rots;
  vector<double> tims;
  int pose_size;
  if (session) {
    pose_size = session->poses.size();
    for (size_t i = 0; i < session->poses.size(); ++i) {
      rots.push_back(session->poses[i].block<3,3>(0,0));
      poss.push_back(session->poses[i].block<3,1>(0,3));
      tims.push_back(session->times.empty() ? double(i) : session->times[i]);
    }
  } else {
    prename = prename + "/datas/benchmark_realworld/";
    pose_size = read_pose(tims, rots, poss, prename);
  }
  
  balm_ros::require(pose_size >= 2, "Need at least two realworld poses under " + prename);
  for(int m=0; m<pose_size; m++)
  {
    string filename = session ? session->scans[m] : prename + "full" + to_string(m) + ".pcd";

    pcl::PointCloud<PointType>::Ptr pl_ptr(new pcl::PointCloud<PointType>());
    pcl::PointCloud<pcl::PointXYZI> pl_tem;
    balm_ros::require(pcl::io::loadPCDFile(filename, pl_tem) == 0 && !pl_tem.empty(), "Cannot load " + filename);
    for(pcl::PointXYZI &pp: pl_tem.points)
    {
      PointType ap;
      ap.x = pp.x; ap.y = pp.y; ap.z = pp.z;
      ap.intensity = pp.intensity;
      pl_ptr->push_back(ap);
    }

    pl_fulls.push_back(pl_ptr);

    IMUST curr;
    curr.R = rots[m]; curr.p = poss[m]; curr.t = tims[m];
    x_buf.push_back(curr);
  }
  

}

void data_show(vector<IMUST> x_buf, vector<pcl::PointCloud<PointType>::Ptr> &pl_fulls)
{
  IMUST es0 = x_buf[0];
  for(uint i=0; i<x_buf.size(); i++)
  {
    x_buf[i].p = es0.R.transpose() * (x_buf[i].p - es0.p);
    x_buf[i].R = es0.R.transpose() * x_buf[i].R;
  }

  pcl::PointCloud<PointType> pl_send, pl_path;
  int winsize = x_buf.size();
  for(int i=0; i<winsize; i++)
  {
    pcl::PointCloud<PointType> pl_tem = *pl_fulls[i];
    down_sampling_voxel(pl_tem, 0.05);
    pl_transform(pl_tem, x_buf[i]);
    pl_send += pl_tem;

    if((i%200==0 && i!=0) || i == winsize-1)
    {
      pub_pl_func(pl_send, pub_show);
      pl_send.clear();
      balm_ros::preview_pause(0.5);
    }

    PointType ap;
    ap.x = x_buf[i].p.x();
    ap.y = x_buf[i].p.y();
    ap.z = x_buf[i].p.z();
    ap.curvature = i;
    pl_path.push_back(ap);
  }

  pub_pl_func(pl_path, pub_path);
}

void write_world_poses(std::ostream& poses, const vector<IMUST>& states,
                       const Eigen::Matrix3d& map_rotation, const Eigen::Vector3d& map_position)
{
  poses << std::setprecision(17);
  for (const auto& state : states)
  {
    Eigen::Matrix<double, 3, 4> matrix;
    matrix.leftCols<3>() = map_rotation * state.R;
    matrix.col(3) = map_rotation * state.p + map_position;
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 4; ++col)
        poses << matrix(row, col) << (row == 2 && col == 3 ? '\n' : ' ');
  }
}

int main(int argc, char **argv)
{
  auto n = balm_ros::initialize(argc, argv, "benchmark_realworld");
  auto cleanup = balm_ros::session(n, [&] { pub_test.reset(); pub_path.reset(); pub_show.reset(); pub_cute.reset(); });
  try {
  pub_test = n->create_publisher<sensor_msgs::msg::PointCloud2>("/map_test", balm_ros::map_qos());
  pub_path = n->create_publisher<sensor_msgs::msg::PointCloud2>("/map_path", balm_ros::map_qos());
  pub_show = n->create_publisher<sensor_msgs::msg::PointCloud2>("/map_show", balm_ros::map_qos());
  pub_cute = n->create_publisher<sensor_msgs::msg::PointCloud2>("/map_cute", balm_ros::map_qos());

  string prename, ofname;
  vector<IMUST> x_buf;
  vector<pcl::PointCloud<PointType>::Ptr> pl_fulls;

  voxel_size = n->declare_parameter<double>("voxel_size", 1.0);
  string file_path;
  file_path = n->declare_parameter<std::string>("file_path", balm_ros::package_path());
  const auto output_poses = n->declare_parameter<std::string>("output_poses", "");
  const auto preview_path = n->declare_parameter<std::string>("preview_poses", "");
  const auto session_dir = n->declare_parameter<std::string>("session_dir", "");
  const auto output_dir = n->declare_parameter<std::string>("output_dir", "");
  const bool save_map = n->declare_parameter("save_map", true);
  std::unique_ptr<ba_session::Input> input;
  std::filesystem::path result_dir;
  if (!session_dir.empty() || ba_session::detected(file_path))
    input = std::make_unique<ba_session::Input>(session_dir.empty() ? file_path : session_dir);
  if (!output_poses.empty() && std::filesystem::exists(output_poses))
    throw std::runtime_error("Choose a new output_poses path");

  balm_ros::require(voxel_size > 0.0, "voxel_size must be positive");
  read_file(x_buf, pl_fulls, file_path, input.get());
  if (input) {
    result_dir = ba_session::new_output(*input, output_dir, "balm2");
    RCLCPP_INFO(n->get_logger(), "Direct RPGO session: %s; output: %s", input->root.c_str(), result_dir.c_str());
  }

  IMUST es0 = x_buf[0];
  for(uint i=0; i<x_buf.size(); i++)
  {
    x_buf[i].p = es0.R.transpose() * (x_buf[i].p - es0.p);
    x_buf[i].R = es0.R.transpose() * x_buf[i].R;
  }
  std::function<void(int, bool, const vector<IMUST>&)> preview;
  bool preview_enabled = !preview_path.empty();
  if (preview_enabled)
  {
    preview = [&](int iteration, bool accepted, const vector<IMUST>& states) {
      if (!preview_enabled)
        return;
      try
      {
        const auto staging = preview_path + ".tmp";
        std::ofstream snapshot;
        snapshot.exceptions(std::ios::badbit | std::ios::failbit);
        snapshot.open(staging);
        snapshot << "# Iteration " << iteration << (accepted ? " (accepted)" : " (rejected)") << '\n';
        // Anchor every preview the same way as the final exported trajectory.
        const Eigen::Matrix3d rotation = es0.R * states.front().R.transpose();
        write_world_poses(snapshot, states, rotation, es0.p - rotation * states.front().p);
        snapshot.close();
        std::filesystem::rename(staging, preview_path);
      }
      catch (const std::exception& error)
      {
        preview_enabled = false;
        RCLCPP_WARN(n->get_logger(), "Disabling BA preview: %s", error.what());
      }
    };
  }

  win_size = x_buf.size();
  printf("The size of poses: %d\n", win_size);

  data_show(x_buf, pl_fulls);
  printf("Check the point cloud with the initial poses.\n");
  if (balm_ros::interactive()) printf("If no problem, input '1' to continue or '0' to exit...\n");
  balm_ros::wait_for_input();

  pcl::PointCloud<PointType> pl_full, pl_surf, pl_path, pl_send;
  for(int iterCount=0; iterCount<1; iterCount++)
  { 
    unordered_map<VOXEL_LOC, OCTO_TREE_ROOT*> surf_map;

    eigen_value_array[0] = 1.0 / 16;
    eigen_value_array[1] = 1.0 / 16;
    eigen_value_array[2] = 1.0 / 9;

    for(int i=0; i<win_size; i++)
      cut_voxel(surf_map, *pl_fulls[i], x_buf[i], i);

    pcl::PointCloud<PointType> pl_send;
    pub_pl_func(pl_send, pub_show);

    pcl::PointCloud<PointType> pl_cent; pl_send.clear();
    VOX_HESS voxhess;
    for(auto iter=surf_map.begin(); iter!=surf_map.end() && rclcpp::ok(); iter++)
    {
      iter->second->recut(win_size);
      iter->second->tras_opt(voxhess, win_size);
      iter->second->tras_display(pl_send, win_size);
    }

    pub_pl_func(pl_send, pub_cute);
    printf("\nThe planes (point association) cut by adaptive voxelization.\n");
    printf("If the planes are too few, the optimization will be degenerated and fail.\n");
    if (balm_ros::interactive()) printf("If no problem, input '1' to continue or '0' to exit...\n");
    balm_ros::wait_for_input();
    pl_send.clear(); pub_pl_func(pl_send, pub_cute);

    if(voxhess.plvec_voxels.size() < 3 * x_buf.size())
    {
      printf("Initial error too large.\n");
      printf("Please loose plane determination criteria for more planes.\n");
      printf("The optimization is terminated.\n");
      throw std::runtime_error("Insufficient planes for realworld optimization");
    }

    BALM2 opt_lsv;
    opt_lsv.damping_iter(x_buf, voxhess, preview);

    for(auto iter=surf_map.begin(); iter!=surf_map.end();)
    {
      delete iter->second;
      surf_map.erase(iter++);
    }
    surf_map.clear();

    malloc_trim(0);
  }

  if (!output_poses.empty())
  {
    std::ofstream poses;
    poses.exceptions(std::ios::badbit | std::ios::failbit);
    poses.open(output_poses);
    write_world_poses(poses, x_buf, es0.R, es0.p);
    poses.close();
  }

  if (input) {
    ba_session::Poses poses;
    for (const auto& state : x_buf) {
      Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
      pose.block<3,3>(0,0) = state.R;
      pose.block<3,1>(0,3) = state.p;
      poses.push_back(pose);
    }
    ba_session::finish(*input, poses, result_dir, save_map);
    RCLCPP_INFO(n->get_logger(), "Session optimization completed: %s", result_dir.c_str());
  }

  printf("\nRefined point cloud is publishing...\n");
  malloc_trim(0);
  data_show(x_buf, pl_fulls);
  printf("\nRefined point cloud is published.\n");

  return balm_ros::finish();

  } catch (const balm_ros::Cancelled&) {
    return 0;
  } catch (const std::exception& error) {
    RCLCPP_ERROR(n->get_logger(), "%s", error.what());
    return 1;
  }
}


