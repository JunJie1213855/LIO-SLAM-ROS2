#pragma once

#include "balm.h"

namespace uni_ba {
/*
 * @brief 保存近邻几何验证及有效秩加权后的区域图边。
 */
struct GeometryLink {
  size_t from;            // 当前层起点索引。
  size_t to;              // 当前层终点索引。
  double divergence;      // sigma / sqrt(全局支持比例)，米。
  double support;         // 后验内点质量除以全部源采样点数。
  double effective_rank;  // 归一化信息谱熵指数。
  Matrix6 information;    // 源帧右扰动坐标下的点到平面信息矩阵。
  double weight;          // trace(归一化信息)/6 乘有效秩惩罚。
};

/*
 * @brief 将相对位姿误差投影至几何可观测子空间，保留降秩约束。
 */
class ProjectedPoseFactor : public gtsam::NoiseModelFactor {
 public:
  /*
   * @brief 保存相对位姿观测和 r×6 白化投影矩阵。
   */
  ProjectedPoseFactor(size_t from, size_t to, gtsam::Pose3 measurement,
                      gtsam::Matrix projection);
  /*
   * @brief 计算投影后的 Logmap 误差和完整右扰动链式雅可比。
   */
  gtsam::Vector unwhitenedError(
      const gtsam::Values& values,
      gtsam::OptionalMatrixVecType jacobians = nullptr) const override;

 private:
  gtsam::Pose3 measurement_;  // 从终点帧到起点帧的测量。
  gtsam::Matrix projection_;  // 只包含保留方向的白化投影。
};

/*
 * @brief 按几何信息图划分空间区域并递归执行 LiDAR 束调整。
 *
 * 参考用户 DIVE-Mapping 笔记的散度、有效秩和阈值 Normalized Cut。
 * 当前位姿提供初始对齐，各层采用硬预算限制单次区域 BA 规模。
 */
class AdaHBA : public BABase<AdaHBA> {
 public:
  using BABase::BABase;  // 使用公共配置校验入口。

  /*
   * @brief 执行自适应区域优化并传播至全部输入帧。
   */
  Poses optimizeImpl(const Problem& problem) const;

  /*
   * @brief 在空间候选帧间计算散度、点到平面信息及有效秩权重。
   */
  std::vector<GeometryLink> geometryGraph(
      const Problem& problem, const Poses* poses = nullptr,
      const std::vector<size_t>* owners = nullptr) const;

  /*
   * @brief 扫描边阈值选择 Normalized Cut 分区，超硬预算时确定性二分。
   * @param count 当前层帧数。
   * @param links 已通过几何验证的加权边。
   * @return 每个节点恰好归属一个区域的分区。
   */
  std::vector<std::vector<size_t>> partition(
      size_t count, const std::vector<GeometryLink>& links) const;

 private:
  /*
   * @brief 优化当前层空间区域，构建上层子地图并回传修正。
   */
  Poses refine(const Problem& problem, int level,
               std::vector<size_t>* leaf_owners = nullptr) const;

  /*
   * @brief 以原始测量、BA 后可观测几何方向和输入轨迹正则融合全部原始帧。
   */
  Poses reconcile(const Problem& problem, const Poses& hierarchical,
                  const std::vector<size_t>& owners) const;
};
}  // namespace uni_ba
