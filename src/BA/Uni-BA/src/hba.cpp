#include "hba.h"

#include <future>
#include <iostream>
#include <numeric>

namespace uni_ba {
Poses HBA::optimizeImpl(const Problem& problem) const {
  auto poses = refine(problem, config_.levels);
  // 分层结果已逐层恢复到全部原始帧，默认直接输出，避免重建全原始帧地图和图。
  if (!config_.final_global_ba) {
    std::clog << "Uni-BA hierarchical optimization complete; propagated poses="
              << poses.size() << '\n';
    return poses;
  }
  // 全局收尾仅在显式启用时复制原始点云问题，常规分层路径无需这份副本。
  Problem initialized = problem;
  initialized.poses = std::move(poses);
  // 分层结果用于初始化，最终重新使用原始观测构图，避免重复计入中间后验。
  std::clog << "Uni-BA final original-frame joint refinement\n";
  return BALM(config_).optimize(initialized);
}

Poses HBA::refine(const Problem& problem, int remaining_levels) const {
  const size_t count = problem.poses.size();
  const auto context =
      "hba.L" + std::to_string(config_.levels - remaining_levels);
  Stage level_stage(config_.profiler, context, count);
  // 到达顶层或帧数不足一个窗口时，直接求解当前层。
  if (remaining_levels <= 1 || count <= size_t(config_.window_size)) {
    if (config_.hierarchy) {
      RegionRecord record{config_.levels - remaining_levels, {}};
      for (size_t i = 0; i < count; ++i) {
        if (problem.members.empty())
          record.frames.push_back(i);
        else
          record.frames.insert(record.frames.end(), problem.members[i].begin(),
                               problem.members[i].end());
      }
      config_.hierarchy->regions.push_back(std::move(record));
    }
    Config local = config_;
    local.profile_context = context + ".top";
    return BALM(local).optimizeWindow(problem);
  }
  // 末窗口覆盖轨迹尾部后立即停止，保留其不足标准长度的有效成员。
  std::vector<size_t> starts;
  for (size_t start = 0; start < count; start += config_.stride) {
    starts.push_back(start);
    if (start + config_.window_size >= count) break;
  }
  if (starts.size() >= count) return BALM(config_).optimizeWindow(problem);
  std::vector<Poses> windows(starts.size());
  auto optimize_window = [&](size_t index) {
    const size_t start = starts[index];
    const size_t end = std::min(count, start + config_.window_size);
    Problem window;
    window.poses.assign(problem.poses.begin() + start,
                        problem.poses.begin() + end);
    window.clouds.assign(problem.clouds.begin() + start,
                         problem.clouds.begin() + end);
    // 窗口只接收两端都在区间内的观测，并将全层索引转换成窗口索引。
    for (auto edge : problem.edges) {
      if (edge.from >= start && edge.to >= start && edge.from < end &&
          edge.to < end) {
        edge.from -= start;
        edge.to -= start;
        window.edges.push_back(edge);
      }
    }
    try {
      Config local = config_;
      local.profile_context = context + ".R" + std::to_string(index);
      return BALM(local).optimizeWindow(window);
    } catch (const std::exception& error) {
      throw std::runtime_error(
          "HBA remaining_levels=" + std::to_string(remaining_levels) +
          " window=[" + std::to_string(start) + "," + std::to_string(end) +
          "): " + error.what());
    }
  };
  // 分批启动独立求解任务以限制并发数，每个任务拥有独立地图和因子图。
  for (size_t first = 0; first < starts.size(); first += config_.threads) {
    std::vector<std::future<Poses>> jobs;
    const size_t end = std::min(starts.size(), first + size_t(config_.threads));
    for (size_t index = first; index < end; ++index)
      jobs.push_back(std::async(std::launch::async, optimize_window, index));
    for (size_t index = first; index < end; ++index)
      windows[index] = jobs[index - first].get();
  }
  auto merge_stage =
      std::make_unique<Stage>(config_.profiler, context + ".merge", count);
  Problem upper;
  std::vector<size_t> owner(count);
  Poses relative(count);
  for (size_t index = 0; index < starts.size(); ++index) {
    const size_t start = starts[index];
    const size_t end = index + 1 < starts.size() ? starts[index + 1] : count;
    upper.poses.push_back(windows[index].front());
    Cloud cloud;
    // 重叠窗口共享优化观测，但每帧几何只分配给一个子地图。
    // 保存成员到锚帧的相对位姿，以便上层修正后恢复全部原始帧。
    for (size_t frame = start; frame < end; ++frame) {
      owner[frame] = index;
      relative[frame] =
          windows[index].front().between(windows[index][frame - start]);
      for (const auto& point : problem.clouds[frame])
        cloud.push_back(relative[frame].transformFrom(point));
    }
    upper.clouds.push_back(downsample(cloud, config_.merged_downsample));
    RegionRecord record{config_.levels - remaining_levels, {}};
    for (size_t frame = start; frame < end; ++frame) {
      if (problem.members.empty())
        record.frames.push_back(frame);
      else
        record.frames.insert(record.frames.end(),
                             problem.members[frame].begin(),
                             problem.members[frame].end());
    }
    upper.members.push_back(record.frames);
    if (config_.hierarchy)
      config_.hierarchy->regions.push_back(std::move(record));
  }
  // 将跨子地图测量转换到锚帧坐标，并同步变换右局部误差的信息矩阵。
  // Z_ab = A_i * Z_ij * A_j.inverse()，误差协方差按 Ad(A_j) 传播。
  for (auto edge : problem.edges) {
    const size_t from = edge.from, to = edge.to;
    if (owner[from] == owner[to]) continue;
    edge.from = owner[from];
    edge.to = owner[to];
    edge.measurement =
        relative[from] * edge.measurement * relative[to].inverse();
    const Matrix6 inverse_adjoint = relative[to].inverse().AdjointMap();
    edge.information =
        inverse_adjoint.transpose() * edge.information * inverse_adjoint;
    upper.edges.push_back(edge);
  }
  // 上层只优化锚帧，下传时使用 T_frame = T_anchor * T_anchor_frame。
  merge_stage.reset();
  const auto corrected = refine(upper, remaining_levels - 1);
  Poses result(count);
  for (size_t frame = 0; frame < count; ++frame)
    result[frame] = corrected[owner[frame]] * relative[frame];
  return result;
}
}  // namespace uni_ba
