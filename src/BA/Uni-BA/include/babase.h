#pragma once

#include "voxelmap.hpp"

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <string>

namespace uni_ba {
using Matrix6 = Eigen::Matrix<double, 6, 6>;

/*
 * @brief 保存一条里程计或回环的相对位姿观测。
 *
 * measurement = T_from.inverse() * T_to，将 to 帧中的点变换到 from 帧。
 * 信息矩阵对应 Log(measurement.inverse() * T_from.inverse() * T_to)，
 * 使用 GTSAM Pose3 的右局部坐标，顺序为旋转 xyz、平移 xyz。
 */
struct Edge {
  size_t from;                 // 起点在当前优化问题中的帧索引，从零开始。
  size_t to;                   // 终点在当前优化问题中的帧索引，从零开始。
  bool loop;                   // true 表示回环观测，false 表示里程计观测。
  gtsam::Pose3 measurement;     // 从终点帧到起点帧的相对位姿测量。
  Matrix6 information;         // 六维相对位姿误差的对称正定信息矩阵。
};

/*
 * @brief 保存 BALM 与 HBA 共用的因子、求解器和分层参数。
 *
 * 长度单位为米，角度单位为弧度。sigma 参数为标准差。
 * 使用前通过 validate() 检查参数范围。
 */
struct Config {
  std::string preview_poses;             // 可选的原始帧迭代位姿快照路径，用于在线预览。
  MapConfig map;                         // 自适应八叉树和平面提取参数。
  bool prior = true;                     // 是否为全局首帧添加位姿先验。
  bool odometry = false;                 // 是否使用输入图中的里程计边。
  bool loop = false;                     // 是否使用输入图中的回环边。
  bool lidar = true;                     // 是否生成跨帧 LiDAR 平面因子。
  double lidar_sigma = .05;              // LiDAR 残差的白化标准差，单位为米。
  double loop_huber = 1.345;             // 回环 Huber 阈值，零表示关闭鲁棒核。
  double lidar_huber = 0.;               // 平面残差块的 Huber 阈值，零表示关闭。
  double prior_rotation_sigma = 1e-4;    // 首帧旋转先验标准差，单位为弧度。
  double prior_translation_sigma = 1e-4; // 首帧平移先验标准差，单位为米。
  std::string weight_mode = "point_count"; // 平面权重模式，可选 point_count 或 uniform。
  int outer_iterations = 5;             // 重建体素关联的最大外循环次数。
  int lm_iterations = 10;               // 每次固定关联下的最大 LM 迭代次数。
  double relative_tolerance = 1e-4;      // 内外循环的目标函数收敛阈值。
  double downsample = .1;               // 输入点云降采样边长，零表示关闭。
  int levels = 3;                       // 包含当前层和顶层的最大分层层数。
  int window_size = 10;                 // 局部优化窗口包含的最大帧数。
  int stride = 5;                       // 相邻窗口起点之间的帧数。
  int threads = 4;                      // 同时求解局部窗口的最大任务数。
  bool final_global_ba = false;         // 分层传播后是否额外执行全原始帧联合 BA，开启会增加内存。
  double merged_downsample = .05;       // 合并子地图的降采样边长，零表示关闭。
};

/*
 * @brief 保存单次优化的初始位姿、局部坐标系点云和相对位姿观测。
 *
 * poses 与 clouds 按帧一一对应，所有边端点均使用本问题的局部帧索引。
 */
struct Problem {
  Poses poses;                 // 各帧从局部坐标系到当前世界坐标系的初始位姿。
  std::vector<Cloud> clouds;    // 各帧局部坐标系下的有限点集。
  std::vector<Edge> edges;      // 里程计与回环测量，是否启用由 Config 决定。
};

/*
 * @brief 将当前轨迹原子写入可选预览文件，空路径时直接返回。
 * @param path 预览文件路径，其父目录由调用方创建。
 * @param poses 按输入帧排列的局部到世界位姿。
 */
void writePreview(const std::string& path, const Poses& poses);

/*
 * @brief 用每个体素内的质心对点云降采样。
 * @param cloud 局部坐标系下的有限点集。
 * @param resolution 体素边长，单位为米，零表示返回原点云的副本。
 * @return 按体素索引排序的质心点集。
 * @throws std::runtime_error 点坐标无法转换为受支持的体素索引。
 */
Cloud downsample(const Cloud& cloud, double resolution);

/*
 * @brief 读取并校验 ODOM/LOOP 文本图或 RPGO Session 的 posegraph.g2o。
 * @param path 文件路径，空路径返回空边集，具体行格式见 README。
 * @param pose_count 输入帧数，用于校验边端点及 g2o 顶点索引。
 * @note Session g2o 按相邻编号识别里程计，其余边识别为回环。
 *       g2o 信息矩阵从平移、旋转顺序重排为 Pose3 的旋转、平移顺序。
 * @return 保存原始测量和六维信息矩阵的观测边。
 * @throws std::runtime_error 文件不可读、格式无效、信息矩阵非正定或边重复。
 */
std::vector<Edge> readGraph(const std::string& path, size_t pose_count);

/*
 * @brief 将首帧锚定约束及已启用的里程计、回环因子追加到图中。
 * @param graph 接收新因子的目标图。
 * @param problem 提供初始首帧位姿和相对位姿测量的优化问题。
 * @param config 因子开关、先验标准差和鲁棒核参数。
 * @param local_anchor 为 true 时固定窗口首帧，为 false 时添加全局软先验。
 * @throws std::runtime_error 全局求解未启用首帧先验。
 */
void addPoseFactors(gtsam::NonlinearFactorGraph& graph, const Problem& problem,
                    const Config& config, bool local_anchor);

/*
 * @brief 校验配置中的有限性、数值范围及支持的权重模式。
 * @throws std::runtime_error 任一配置不满足求解器要求。
 */
void validate(const Config& config);

/*
 * @brief 使用 CRTP 为各类 BA 提供参数校验和统一优化入口。
 * @tparam Derived 提供 Poses optimizeImpl(const Problem&) const 的派生类。
 */
template<class Derived>
class BABase {
 public:
  /*
   * @brief 保存并校验优化配置，配置无效时抛出 std::runtime_error。
   */
  explicit BABase(Config config) : config_(std::move(config)) { validate(config_); }

  /*
   * @brief 检查帧数与点云数量后，调用派生类的优化实现。
   * @param problem 至少包含两帧且位姿与点云数量一致的优化输入。
   * @return 与输入帧顺序一致的优化后位姿。
   * @throws std::runtime_error 输入数量不合法，或派生求解器检测到失败。
   */
  Poses optimize(const Problem& problem) const {
    if (problem.poses.size() != problem.clouds.size() || problem.poses.size() < 2)
      throw std::runtime_error("Require at least two poses and matching clouds");
    return static_cast<const Derived&>(*this).optimizeImpl(problem);
  }
 protected:
  Config config_;  // 当前算法实例使用的已校验配置副本。
};
}  // namespace uni_ba
