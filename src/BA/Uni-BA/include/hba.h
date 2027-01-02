#pragma once

#include "balm.h"

namespace uni_ba {
/*
 * @brief 通过重叠窗口和递归子地图优化轨迹，并将顶层修正传播到原始帧。
 *
 * 局部窗口复用 BALM 求解器。每帧几何仅归属一个上层子地图，保留
 * 原始帧到锚帧的相对位姿以传播上层修正。可显式启用全原始帧联合 BA，
 * 此可选阶段需要额外构建完整地图和因子图，应根据内存容量选择。
 */
class HBA : public BABase<HBA> {
 public:
  using BABase::BABase;  // 继承接收并校验 Config 的构造函数。

  /*
   * @brief 为 CRTP 入口执行分层优化、轨迹传播和可选的全轨迹联合优化。
   * @param problem 原始帧点云、初始轨迹和测量边。
   * @return 数量和顺序均与原始轨迹一致的优化位姿。
   */
  Poses optimizeImpl(const Problem& problem) const;
 private:
  /*
   * @brief 并行优化当前层窗口，递归优化子地图并向成员帧传播修正。
   * @param problem 当前层的帧或子地图优化问题。
   * @param remaining_levels 包含当前层在内的剩余层数，最小为一。
   * @return 当前层各帧在上层修正后的位姿。
   * @throws std::runtime_error 局部或上层 BALM 求解失败。
   */
  Poses refine(const Problem& problem, int remaining_levels) const;
};
}  // namespace uni_ba
