#pragma once

#include <sys/resource.h>

#include <chrono>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

namespace uni_ba {
/*
 * @brief 线程安全地记录阶段时间、进程 CPU 时间及 Linux RSS/匿名内存。
 *
 * CSV 中的阶段允许嵌套。并行阶段的耗时是各任务工作量，不能直接相加
 * 当作总墙钟时间。RSS 是阶段边界快照，外部采样补充阶段内的峰值。
 */
class Profiler {
 public:
  /*
   * @brief 在调用方指定的已存在目录中创建 CSV 日志。
   */
  explicit Profiler(const std::string& path) : started_(Clock::now()) {
    file_.exceptions(std::ios::badbit | std::ios::failbit);
    file_.open(path);
    file_ << "event,phase,thread,wall_s,monotonic_s,duration_s,cpu_s,rss_kib,"
             "hwm_kib,anon_"
             "kib,frames,points\n";
  }

  /*
   * @brief 写入阶段边界与资源快照。
   */
  void record(const std::string& event, const std::string& phase,
              double duration, size_t frames, size_t points) {
    long rss = 0, peak = 0, anonymous = 0;
    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line)) {
      std::istringstream row(line);
      std::string name;
      long value;
      if (!(row >> name >> value)) continue;
      if (name == "VmRSS:") rss = value;
      if (name == "VmHWM:") peak = value;
      if (name == "RssAnon:") anonymous = value;
    }
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    const double cpu = usage.ru_utime.tv_sec + usage.ru_utime.tv_usec * 1e-6 +
                       usage.ru_stime.tv_sec + usage.ru_stime.tv_usec * 1e-6;
    std::lock_guard<std::mutex> lock(mutex_);
    file_.precision(12);
    file_ << event << ',' << phase << ',' << std::this_thread::get_id() << ','
          << std::chrono::duration<double>(Clock::now() - started_).count()
          << ','
          << std::chrono::duration<double>(Clock::now().time_since_epoch())
                 .count()
          << ',' << duration << ',' << cpu << ',' << rss << ',' << peak << ','
          << anonymous << ',' << frames << ',' << points << '\n';
    file_.flush();
  }

 private:
  using Clock = std::chrono::steady_clock;
  Clock::time_point started_;  // 本次采样的单调时间基准。
  std::ofstream file_;         // CSV 输出文件。
  std::mutex mutex_;           // 串行化多个求解任务的事件输出。
};

/*
 * @brief 通过作用域边界记录阶段的起止时间及资源快照。
 */
class Stage {
 public:
  /*
   * @brief 开始可选阶段采样，空 profiler 时不读取资源状态。
   */
  Stage(std::shared_ptr<Profiler> profiler, std::string name, size_t frames = 0,
        size_t points = 0)
      : profiler_(std::move(profiler)),
        name_(std::move(name)),
        frames_(frames),
        points_(points),
        started_(std::chrono::steady_clock::now()) {
    if (profiler_) profiler_->record("begin", name_, 0., frames_, points_);
  }

  /*
   * @brief 结束阶段。诊断日志失败不会在异常展开期间再次抛出。
   */
  ~Stage() {
    if (!profiler_) return;
    try {
      profiler_->record("end", name_,
                        std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - started_)
                            .count(),
                        frames_, points_);
    } catch (...) {
    }
  }
  Stage(const Stage&) = delete;
  Stage& operator=(const Stage&) = delete;

 private:
  std::shared_ptr<Profiler> profiler_;  // 可选的共享记录器。
  std::string name_;                    // 层级、区域及阶段标识。
  size_t frames_;                       // 该阶段涉及的当前层节点数。
  size_t points_;                       // 调用方提供的点数或候选规模。
  std::chrono::steady_clock::time_point started_;  // 阶段起始时间。
};
}  // namespace uni_ba
