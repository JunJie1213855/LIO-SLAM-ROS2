#pragma once

#include "babase.h"

#include <gtsam/nonlinear/NonlinearFactor.h>

namespace uni_ba {
/*
 * @brief 使用每帧点簇统计量构造多位姿 LiDAR 平面因子。
 *
 * 每帧贡献四维压缩残差，点数加权时总平方范数等于 N * lambda_min(C)。
 * 每次求值重新拟合平面，解析雅可比包含质心、法向量及跨帧依赖。
 * 本类保存统计量副本，可在生成因子后释放原八叉树。
 */
class LidarBAFactor : public gtsam::NoiseModelFactor {
 public:
  /*
   * @brief 保存点簇，按观测帧索引建立因子键，并配置白化与鲁棒核。
   * @param moments 同一平面叶节点内已调用 finish() 的非空帧统计量。
   * @param config LiDAR 噪声标准差、平面权重模式和可选 Huber 阈值。
   */
  LidarBAFactor(std::vector<FrameMoments> moments, const Config& config);

  /*
   * @brief 计算未白化的压缩平面残差及可选的解析雅可比。
   * @param values 包含所有因子键所对应 Pose3 的当前估计。
   * @param jacobians 非空时写入与 keys() 顺序一致的 4M×6 雅可比矩阵。
   * @return 按观测帧排列的 4M 维残差，M 为观测帧数量。
   * @throws std::runtime_error 协方差无效，或求导所需特征值间隔过小。
   */
  gtsam::Vector unwhitenedError(const gtsam::Values& values,
      gtsam::OptionalMatrixVecType jacobians = nullptr) const override;
 private:
  std::vector<FrameMoments> moments_;  // 按因子键顺序保存的局部坐标系点簇统计量。
  double scale_;                      // 等体素权重时取 1/sqrt(N)，点数权重时取 1。
};

/*
 * @brief 联合优化位姿先验、里程计、回环和多帧 LiDAR 平面因子。
 *
 * 外循环按当前位姿重建八叉树关联，内循环固定关联并调用 GTSAM LM。
 * 使用解析雅可比与 Gauss–Newton Hessian 近似。
 */
class BALM : public BABase<BALM> {
 public:
  using BABase::BABase;  // 继承接收并校验 Config 的构造函数。

  /*
   * @brief 为 CRTP 全局入口执行带首帧软先验的联合 BA。
   * @return 与输入顺序一致的全局优化位姿。
   */
  Poses optimizeImpl(const Problem& problem) const;

  /*
   * @brief 固定局部首帧并优化窗口，供 HBA 构建子地图。
   * @param problem 使用窗口局部帧索引的有效优化问题。
   * @return 保持首帧坐标基准的窗口优化位姿。
   */
  Poses optimizeWindow(const Problem& problem) const;
 private:
  /*
   * @brief 构建四类因子并执行关联重建与 LM 迭代。
   * @param local_anchor 为 true 时固定首帧，否则使用配置中的软先验。
   * @throws std::runtime_error 缺少有效平面、图不连通或目标函数非有限。
   */
  Poses solve(const Problem& problem, bool local_anchor) const;
};
}  // namespace uni_ba
