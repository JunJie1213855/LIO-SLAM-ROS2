#pragma once
#include <gtsam/geometry/Pose3.h>
#include <Eigen/Eigenvalues>
#include <array>
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <cmath>
#include <map>
#include <memory>
#include <unordered_map>
#include <vector>

namespace uni_ba {
using Cloud = std::vector<Eigen::Vector3d>;
using Poses = std::vector<gtsam::Pose3>;
/*
 * @brief 保存单帧点簇的在线均值和中心二阶矩。
 *
 * scatter = sum((p - mean) * (p - mean).transpose())。
 * finish() 生成满足 root * root.transpose() = scatter / count 的协方差平方根。
 */
struct FrameMoments {
  size_t frame = 0;                                    // 所属帧在当前优化问题中的索引。
  size_t count = 0;                                    // 已累计的点数。
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();        // 点簇在累计坐标系下的质心。
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();     // 未除以点数的中心二阶矩。
  Eigen::Matrix3d root = Eigen::Matrix3d::Zero();        // 调用 finish() 后得到的协方差平方根。

  /*
   * @brief 使用 Welford 更新累计一个点，减少二阶矩计算的数值抵消。
   * @param point 与已累计点处于同一坐标系的有限三维坐标。
   * @note 添加新点后需重新调用 finish() 才能使用 root。
   */
  void add(const Eigen::Vector3d& point) {
    ++count;
    const Eigen::Vector3d delta = point - mean;
    mean += delta / double(count);
    scatter += delta * (point - mean).transpose();
  }
  /*
   * @brief 对总体协方差做特征分解，计算用于压缩残差的平方根。
   * @pre count 大于零，所有已累计点均为有限坐标。
   */
  void finish() {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(scatter / double(count));
    root = es.eigenvectors() * es.eigenvalues().cwiseMax(0.).cwiseSqrt().asDiagonal();
  }
};
/*
 * @brief 配置根体素尺度、八叉树细分和跨帧平面筛选条件。
 */
struct MapConfig {
  double voxel_size = 2.;          // 根体素边长，单位为米。
  double eigen_ratio = 0.0625;     // 平面最小与中间特征值之比的上限。
  double min_eigen_gap = 1e-6;     // 中间特征值及其与最小值间隔的下限，单位为平方米。
  int max_depth = 2;               // 最大细分深度，根节点深度为零。
  int min_points = 16;             // 候选节点至少需要的点数。
  int min_frames = 2;              // 平面因子至少需要的不同观测帧数。
};
/*
 * @brief 保存世界系根体素的三维整数索引。
 */
struct VoxelKey {
  std::array<int64_t, 3> index;  // 按 x、y、z 顺序保存 floor(坐标 / 根体素边长)。

  /*
   * @brief 判断两个体素键的三轴索引是否完全相同。
   */
  bool operator==(const VoxelKey& other) const { return index == other.index; }
};
/*
 * @brief 为根体素哈希表组合三个有符号整数坐标的哈希值。
 */
struct VoxelHash {
  /*
   * @brief 计算体素键哈希，哈希冲突由 VoxelKey::operator== 进一步区分。
   */
  size_t operator()(const VoxelKey& key) const {
    size_t value = 0;
    for (auto coordinate : key.index)
      value ^= std::hash<int64_t>{}(coordinate) + 0x9e3779b9 + (value << 6) + (value >> 2);
    return value;
  }
};
/*
 * @brief 在构树期间关联点的观测帧、局部坐标和当前世界坐标。
 */
struct MapPoint {
  size_t frame;           // 点所属的当前优化帧索引。
  Eigen::Vector3d local;  // 观测帧局部坐标，用于累计可随位姿更新的点簇统计量。
  Eigen::Vector3d world;  // 当前世界坐标，用于体素索引、空间细分和平面筛选。
};
/*
 * @brief 表示八叉树中的空间节点，合格的平面叶节点保存按帧统计量。
 *
 * 子节点索引的第 0、1、2 位分别对应 x、y、z 轴正半区。
 */
struct OctreeNode {
  Eigen::Vector3d center;                                 // 当前节点的世界系中心，单位为米。
  double half_size;                                      // 节点立方体的半边长，单位为米。
  std::array<std::unique_ptr<OctreeNode>, 8> children;      // 独占持有的八个子节点，空指针表示未分配。
  std::vector<FrameMoments> moments;                      // 平面叶节点按帧索引排列的局部点簇统计量。
};
/*
 * @brief 管理哈希根体素及自适应八叉树，提取多帧共同观测的平面。
 *
 * 每轮外循环按当前位姿重新构建。根节点拥有整棵树，leaves() 仅提供
 * 合格平面叶节点的只读借用指针。
 */
class VoxelMap {
 public:
  /*
   * @brief 保存已由调用方校验的地图配置。
   */
  explicit VoxelMap(MapConfig config) : config_(config) {}
  /*
   * @brief 清空旧地图，按当前位姿重建根体素、八叉树和平面叶节点。
   * @param clouds 各帧有限点云，坐标保留在各自局部坐标系。
   * @param poses 与点云数量及顺序一致的局部到世界位姿。
   * @throws std::runtime_error 世界坐标超出受支持的体素索引范围。
   * @note 调用本函数会使之前通过 leaves() 获得的叶节点指针失效。
   */
  void build(const std::vector<Cloud>& clouds, const Poses& poses) {
    roots_.clear(); leaves_.clear();
    std::unordered_map<VoxelKey, std::vector<MapPoint>, VoxelHash> buckets;
    for (size_t i = 0; i < clouds.size(); ++i) {
      for (const auto& point : clouds[i]) {
        const Eigen::Vector3d world = poses[i].transformFrom(point);
        VoxelKey key;
        for (int axis = 0; axis < 3; ++axis) {
          // 使用向下取整，使负坐标也落入正确的半开体素区间。
          const double coordinate = std::floor(world[axis] / config_.voxel_size);
          if (!std::isfinite(coordinate) || std::abs(coordinate) > 9e15)
            throw std::runtime_error("Voxel coordinate outside supported range");
          key.index[axis] = static_cast<int64_t>(coordinate);
        }
        buckets[key].push_back({i, point, world});
      }
    }
    // 固定根体素遍历顺序，保证相同输入产生一致的因子排列。
    std::vector<VoxelKey> keys;
    for (const auto& entry : buckets) keys.push_back(entry.first);
    std::sort(keys.begin(), keys.end(), [](const auto& a, const auto& b) { return a.index < b.index; });
    for (const auto& key : keys) {
      auto node = std::make_unique<OctreeNode>();
      for (int axis = 0; axis < 3; ++axis)
        node->center[axis] = (double(key.index[axis]) + .5) * config_.voxel_size;
      node->half_size = config_.voxel_size * .5;
      split(*node, buckets.at(key), 0);
      roots_.emplace(key, std::move(node));
    }
  }
  /*
   * @brief 返回最近一次 build() 提取的合格平面叶节点。
   * @return 当前地图拥有的只读节点指针，生命周期截至重建或地图析构。
   */
  const std::vector<const OctreeNode*>& leaves() const { return leaves_; }
 private:
  /*
   * @brief 筛选当前节点的平面，失败时递归划分八个空间子节点。
   * @param node 当前待处理节点，其中心与半边长已初始化。
   * @param points 落在该节点内且保留局部、世界坐标的观测点。
   * @param depth 当前树深度，根节点从零开始。
   */
  void split(OctreeNode& node, const std::vector<MapPoint>& points, int depth) {
    if (points.size() < size_t(config_.min_points)) return;
    FrameMoments world;
    std::map<size_t, FrameMoments> frames;
    for (const auto& point : points) {
      world.add(point.world);
      frames[point.frame].frame = point.frame;
      frames[point.frame].add(point.local);
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(world.scatter / double(world.count));
    const auto& eigenvalues = es.eigenvalues();
    // 检查平面厚度及特征值间隔，排除线状点集和法向量不稳定的节点。
    const bool planar = eigenvalues[1] > config_.min_eigen_gap &&
        eigenvalues[1] - eigenvalues[0] > config_.min_eigen_gap &&
        eigenvalues[0] <= config_.eigen_ratio * eigenvalues[1];
    // 只有跨帧共面观测才能生成约束多个位姿的 BA 因子。
    if (planar && frames.size() >= size_t(config_.min_frames)) {
      for (auto& entry : frames) { entry.second.finish(); node.moments.push_back(entry.second); }
      leaves_.push_back(&node);
      return;
    }
    if (depth == config_.max_depth) return;
    std::array<std::vector<MapPoint>, 8> children;
    for (const auto& point : points) {
      int index = 0;
      for (int axis = 0; axis < 3; ++axis)
        if (point.world[axis] >= node.center[axis]) index |= 1 << axis;
      children[index].push_back(point);
    }
    for (int index = 0; index < 8; ++index) {
      if (children[index].empty()) continue;
      auto child = std::make_unique<OctreeNode>();
      child->half_size = node.half_size * .5;
      for (int axis = 0; axis < 3; ++axis)
        child->center[axis] = node.center[axis] + ((index & (1 << axis)) ? 1. : -1.) * child->half_size;
      split(*child, children[index], depth + 1);
      node.children[index] = std::move(child);
    }
  }
  MapConfig config_;  // 构树尺度和跨帧平面筛选参数。
  std::unordered_map<VoxelKey, std::unique_ptr<OctreeNode>, VoxelHash> roots_;  // 根体素及其独占节点树。
  std::vector<const OctreeNode*> leaves_;  // 借用 roots_ 所拥有的平面叶节点，重建时清空。
};
}  // namespace uni_ba
