#include "rpgo/Backend.hpp"
#include "Scancontext.h"
#include "rpgo/MapWriter.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <mutex>
#include <optional>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <stdexcept>
#include <thread>

namespace rpgo
{
  namespace
  {
    using Clock = std::chrono::steady_clock;
    gtsam::ISAM2Params graphParameters()
    {
      gtsam::ISAM2Params p;
      p.relinearizeThreshold = 0.01;
      p.relinearizeSkip = 1;
      return p;
    }
    gtsam::Vector6 sigmas(double rotation, double translation)
    {
      gtsam::Vector6 s;
      s << rotation, rotation, rotation, translation, translation, translation;
      return s;
    }
    gtsam::Pose3 pose(const Eigen::Isometry3d &t)
    {
      return gtsam::Pose3(t.matrix());
    }
    double milliseconds(Clock::time_point start)
    {
      return std::chrono::duration<double, std::milli>(Clock::now() - start)
          .count();
    }
    void validate(const Settings &s)
    {
      validateRegistrationSettings(s.registration);
      for (double value :
           {s.candidate_radius_m, s.sc_distance_threshold, s.registration_budget_ms,
            s.prior_translation_sigma, s.prior_rotation_sigma,
            s.odom_translation_sigma, s.odom_rotation_sigma,
            s.loop_translation_sigma, s.loop_rotation_sigma, s.loop_huber_k})
        if (!std::isfinite(value) || value <= 0)
          throw std::invalid_argument(
              "RPGO scales/noise must be finite and positive");
      if (!std::isfinite(s.loop_min_time_separation_s) ||
          s.loop_min_time_separation_s < 0 || !std::isfinite(s.cloud_voxel_size) ||
          s.cloud_voxel_size < 0 || s.sc_distance_threshold > 2 ||
          s.sc_candidate_count < 1 || s.registration_top_k < 1 ||
          s.loop_min_interval < 0 || s.registration_queue_capacity < 1 ||
          s.submap.max_frames < 1 || !std::isfinite(s.submap.max_duration) ||
          s.submap.max_duration <= 0 || !std::isfinite(s.submap.max_travel) ||
          s.submap.max_travel <= 0)
        throw std::invalid_argument("Invalid RPGO retrieval/window/queue settings");
    }
  } // namespace

  Cloud::Ptr downsample(const Cloud::ConstPtr &cloud, double voxel,
                        std::size_t cap)
  {
    Cloud::Ptr result(new Cloud);
    if (!cloud || cloud->empty())
      return result;
    if (voxel > 0)
    {
      pcl::VoxelGrid<pcl::PointXYZI> grid;
      grid.setLeafSize(voxel, voxel, voxel);
      grid.setInputCloud(cloud);
      grid.filter(*result);
    }
    else
      *result = *cloud;
    if (cap && result->size() > cap)
    {
      Cloud::Ptr limited(new Cloud);
      limited->reserve(cap);
      for (std::size_t k = 0; k < cap; ++k)
        limited->push_back((*result)[k * result->size() / cap]);
      return limited;
    }
    return result;
  }
  Cloud::Ptr buildMap(const Snapshot &snapshot, double voxel,
                      std::size_t max_frames, std::size_t cap)
  {
    Cloud::Ptr merged(new Cloud);
    const auto first = max_frames && snapshot.frames.size() > max_frames
                           ? snapshot.frames.size() - max_frames
                           : 0;
    // 拼接地图
    for (std::size_t i = first; i < snapshot.frames.size(); ++i)
    {
      Cloud transformed;
      const auto &f = snapshot.frames[i];
      const auto sampled = downsample(f.cloud, 0, cap);
      pcl::transformPointCloud(*sampled, transformed,
                               f.map_pose.matrix().cast<float>().eval());
      *merged += transformed;
    }
    return downsample(merged, voxel);
  }

  class Backend::Impl
  {
  public:
    Impl(Settings settings, Callbacks callbacks)
        : settings_(std::move(settings)), callbacks_(std::move(callbacks)),
          source_(settings_.submap), isam_(graphParameters())
    {
      validate(settings_);
      prior_ = gtsam::noiseModel::Diagonal::Sigmas(sigmas(
          settings_.prior_rotation_sigma, settings_.prior_translation_sigma));
      odometry_ = gtsam::noiseModel::Diagonal::Sigmas(sigmas(
          settings_.odom_rotation_sigma, settings_.odom_translation_sigma));
      loop_ = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(settings_.loop_huber_k),
          gtsam::noiseModel::Diagonal::Sigmas(sigmas(
              settings_.loop_rotation_sigma, settings_.loop_translation_sigma)));
      worker_ = std::thread(&Impl::worker, this);
    }
    ~Impl()
    {
      // Producers must already have stopped before destruction.
      wait();
      stopping_ = true;
      queue_cv_.notify_all();
      if (worker_.joinable())
        worker_.join();
    }
    template <class... Args>
    void log(LogLevel level, const char *format, Args... args) const noexcept
    {
      if (!callbacks_.log)
        return;
      try
      {
        if constexpr (sizeof...(Args) == 0)
        {
          callbacks_.log(level, std::string(format));
          return;
        }
        else
        {
          const int size = std::snprintf(nullptr, 0, format, args...);
          if (size < 0)
            return;
          std::string text(static_cast<std::size_t>(size) + 1, '\0');
          std::snprintf(text.data(), text.size(), format, args...);
          text.resize(size);
          callbacks_.log(level, text);
        }
      }
      catch (...)
      {
      } // User diagnostics must not kill a registration worker.
    }
    Snapshot snapshot() const
    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      if (faulted_)
        throw std::runtime_error("RPGO pose graph is faulted");
      return snapshot_;
    }
    void wait()
    {
      std::lock_guard<std::mutex> input_lock(input_mutex_);
      std::unique_lock<std::mutex> lock(queue_mutex_);
      idle_cv_.wait(lock, [this]
                    { return tasks_.empty() && !busy_; });
    }
    void notify(const Snapshot &snapshot, bool loop) const noexcept
    {
      if (!callbacks_.on_update)
        return;
      try
      {
        callbacks_.on_update(snapshot, loop);
      }
      catch (const std::exception &e)
      {
        log(LogLevel::Error, "RPGO update callback failed: %s", e.what());
      }
      catch (...)
      {
        log(LogLevel::Error, "RPGO update callback failed");
      }
    }
    bool eligible(std::int64_t stamp, const Eigen::Isometry3d &raw,
                  std::size_t h) const
    {
      if (h >= snapshot_.frames.size())
        return false;
      const auto &past = snapshot_.frames[h];
      // Preserve nanosecond boundaries: exactly 30 seconds is excluded.
      const long double gap = static_cast<long double>(stamp - past.stamp_ns);
      return gap >
                 static_cast<long double>(settings_.loop_min_time_separation_s) *
                     1000000000.0L &&
             (past.odom_pose.translation() - raw.translation()).norm() <=
                 settings_.candidate_radius_m;
    }
    IngestResult ingest(const Keyframe &input)
    {
      std::lock_guard<std::mutex> input_lock(input_mutex_);
      auto reject = [&](const std::string &reason)
      {
        log(LogLevel::Warning, "Ignoring keyframe %llu: %s",
            static_cast<unsigned long long>(input.id), reason.c_str());
        return IngestResult{false, 0, reason};
      };
      if (stopping_ || faulted_)
        return reject("backend stopped or faulted");
      if (last_id_ && input.id <= *last_id_)
        return reject("duplicate or out-of-order keyframe ID");
      if (input.stamp_ns < 0 || (last_stamp_ && input.stamp_ns < *last_stamp_))
        return reject("sensor time moved backwards; start a new session");
      if (!validRigidTransform(input.odom_from_body.matrix()))
        return reject("invalid odometry transform");
      if (!input.cloud)
        return reject("missing body-frame cloud");
      const auto begin = Clock::now();
      Cloud::Ptr finite(new Cloud);
      finite->reserve(input.cloud->size());
      for (auto p : *input.cloud)
      {
        if (!p.getVector3fMap().allFinite())
          continue;
        if (!std::isfinite(p.intensity))
          p.intensity = 0;
        finite->push_back(p);
      }
      auto cloud = downsample(finite, settings_.cloud_voxel_size,
                              settings_.cloud_max_points);
      if (cloud->size() < 10)
        return reject("sparse keyframe after filtering");
      const double filter_ms = milliseconds(begin);
      if (last_id_ && input.id != *last_id_ + 1)
        log(LogLevel::Warning,
            "Keyframe ID gap: %llu followed by %llu; using dense backend indices",
            static_cast<unsigned long long>(*last_id_),
            static_cast<unsigned long long>(input.id));
      std::size_t index;
      bool cooled;
      {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        index = snapshot_.frames.size();
        cooled = !last_loop_ ||
                 index - *last_loop_ >=
                     static_cast<std::size_t>(settings_.loop_min_interval);
      }
      auto source = source_;
      // Local duration arithmetic avoids losing sub-microsecond precision at
      // epoch timestamps.
      const auto origin = first_stamp_.value_or(input.stamp_ns);
      source.append(
          {index, (input.stamp_ns - origin) * 1e-9, input.odom_from_body, cloud});
      Task task;
      task.index = index;
      task.cloud = cloud;
      task.source = source;
      const auto descriptor_begin = Clock::now();
      SCManager sc;
      Descriptor descriptor;
      descriptor.context = sc.makeScancontext(*cloud);
      descriptor.key = sc.makeRingkeyFromScancontext(descriptor.context);
      const double descriptor_ms = milliseconds(descriptor_begin);
      const auto search_begin = Clock::now();
      if (cooled && descriptor.context.squaredNorm() > 0)
      {
        struct Match
        {
          double score;
          std::size_t index;
          double yaw = 0;
        };
        std::vector<Match> matches;
        {
          std::lock_guard<std::mutex> lock(graph_mutex_);
          for (std::size_t h = 0; h < index; ++h)
            if (eligible(input.stamp_ns, input.odom_from_body, h) &&
                descriptors_[h].context.squaredNorm() > 0)
              matches.push_back(
                  {(descriptors_[h].key - descriptor.key).squaredNorm(), h});
        }
        auto less = [](const Match &a, const Match &b)
        {
          return std::pair{a.score, a.index} < std::pair{b.score, b.index};
        };
        const auto count =
            std::min(matches.size(),
                     static_cast<std::size_t>(settings_.sc_candidate_count));
        std::partial_sort(matches.begin(), matches.begin() + count, matches.end(),
                          less);
        matches.resize(count);
        for (auto &m : matches)
        {
          const auto [distance, shift] = sc.distanceBtnScanContext(
              descriptors_[m.index].context, descriptor.context);
          m.score = distance;
          m.yaw = shift * (2 * std::acos(-1.0) / sc.PC_NUM_SECTOR);
        }
        std::erase_if(matches, [&](const Match &m)
                      { return !std::isfinite(m.score) ||
                               m.score >= settings_.sc_distance_threshold; });
        std::sort(matches.begin(), matches.end(), less);
        std::lock_guard<std::mutex> lock(graph_mutex_);
        for (const auto &m : matches)
        {
          if (task.candidates.size() >=
              static_cast<std::size_t>(settings_.registration_top_k))
            break;
          if (std::any_of(task.candidates.begin(), task.candidates.end(),
                          [&](const Candidate &c)
                          {
                            return c.historical > m.index
                                       ? c.historical - m.index <= 2
                                       : m.index - c.historical <= 2;
                          }))
            continue;
          SubmapWindow target(settings_.submap);
          const auto max = static_cast<std::size_t>(settings_.submap.max_frames);
          const auto first = m.index + 1 > max ? m.index + 1 - max : 0;
          for (std::size_t j = first; j <= m.index; ++j)
          {
            const auto &f = snapshot_.frames[j];
            target.append(
                {j, (f.stamp_ns - origin) * 1e-9, f.odom_pose, f.cloud});
          }
          if (source.sharesFrames(target))
            continue;
          task.candidates.push_back({m.index, std::move(target), m.yaw});
          log(LogLevel::Info,
              "SC %zu -> %zu matched: sc_distance=%.4f (< %.4f) yaw=%.1f deg "
              "time_gap=%.3f s distance=%.2f m",
              m.index, index, m.score, settings_.sc_distance_threshold,
              m.yaw * 180 / std::acos(-1.0),
              (input.stamp_ns - snapshot_.frames[m.index].stamp_ns) * 1e-9,
              (input.odom_from_body.translation() -
               snapshot_.frames[m.index].odom_pose.translation())
                  .norm());
        }
      }
      const double search_ms = milliseconds(search_begin);
      {
        // Serialize graph mutations + external notifications, but release
        // graph_mutex_ before user code runs. snapshot() is therefore safe inside
        // on_update.
        std::lock_guard<std::mutex> event_lock(event_mutex_);
        Snapshot update;
        {
          std::lock_guard<std::mutex> lock(graph_mutex_);
          Frame frame;
          frame.input_id = input.id;
          frame.stamp_ns = input.stamp_ns;
          frame.odom_pose = input.odom_from_body;
          frame.cloud = cloud;
          snapshot_.frames.push_back(std::move(frame));
          try
          {
            addGraphNode(index);
          }
          catch (...)
          {
            faulted_ = true;
            throw;
          }
          ++snapshot_.revision;
          update = snapshot_;
        }
        notify(update, false);
      }
      descriptors_.push_back(std::move(descriptor));
      source_ = std::move(source);
      first_stamp_ = origin;
      last_stamp_ = input.stamp_ns;
      last_id_ = input.id;
      if (!task.candidates.empty())
        enqueue(std::move(task));
      std::size_t pending, dropped;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        pending = tasks_.size();
        dropped = dropped_;
      }
      if (index == 0 ||
          Clock::now() - last_ingest_log_ > std::chrono::seconds(5))
      {
        last_ingest_log_ = Clock::now();
        log(LogLevel::Info,
            "Backend timing input=%llu frames=%zu filter=%.1f ms descriptor=%.1f "
            "ms search=%.1f ms ingest=%.1f ms registration_pending=%zu "
            "dropped_tasks=%zu",
            static_cast<unsigned long long>(input.id), index + 1, filter_ms,
            descriptor_ms, search_ms, milliseconds(begin), pending, dropped);
      }
      return {true, index, {}};
    }
    void addGraphNode(std::size_t i)
    {
      gtsam::NonlinearFactorGraph factors;
      gtsam::Values initial;
      const auto raw = pose(snapshot_.frames[i].odom_pose);
      if (!i)
      {
        factors.add(gtsam::PriorFactor<gtsam::Pose3>(0, raw, prior_));
        initial.insert(0, raw);
      }
      else
      {
        const auto delta = pose(snapshot_.frames[i - 1].odom_pose).between(raw);
        factors.add(
            gtsam::BetweenFactor<gtsam::Pose3>(i - 1, i, delta, odometry_));
        initial.insert(i, pose(snapshot_.frames[i - 1].map_pose).compose(delta));
      }
      isam_.update(factors, initial);
      snapshot_.frames[i].map_pose =
          Eigen::Isometry3d(isam_.calculateEstimate<gtsam::Pose3>(i).matrix());
      snapshot_.map_from_odom =
          snapshot_.frames[i].map_pose * snapshot_.frames[i].odom_pose.inverse();
    }
    struct Candidate
    {
      std::size_t historical;
      SubmapWindow target;
      double yaw;
    };
    struct Task
    {
      std::size_t index = 0;
      Cloud::ConstPtr cloud;
      SubmapWindow source;
      std::vector<Candidate> candidates;
      Clock::time_point enqueued;
    };
    std::optional<RegistrationResult> verify(const Task &task,
                                             const Candidate &c)
    {
      const auto &s = settings_.registration;
      const auto source = task.source.cloud(s.voxel, s.max_source);
      const auto target = c.target.cloud(s.voxel, s.max_target);
      const auto current = downsample(task.cloud, s.voxel, s.max_source);
      const Eigen::Matrix4d odom =
          (c.target.entries().back().odom_pose.inverse() *
           task.source.entries().back().odom_pose)
              .matrix();
      auto sc_initial = odom;
      const double odom_yaw = std::atan2(odom(1, 0), odom(0, 0));
      sc_initial.block<3, 3>(0, 0) =
          Eigen::AngleAxisd(c.yaw - odom_yaw, Eigen::Vector3d::UnitZ()) *
          odom.block<3, 3>(0, 0);
      const char *initial = "sc_yaw";
      auto result = registerSubmaps(source, target, current, s, sc_initial);
      if (!result.accepted && (sc_initial - odom).norm() > 1e-6 &&
          result.reason != "few_gicp_points")
      {
        initial = "odom";
        result = registerSubmaps(source, target, current, s, odom);
      }
      log(LogLevel::Info,
          "GICP %zu -> %zu %s: initial=%s mse=%.4f m2 overlap=%.3f "
          "current_overlap=%.3f inliers=%zu info_ratio=%.6f fine_ms=%.1f "
          "stage=%s algorithm=%s device=%s",
          c.historical, task.index, result.accepted ? "accepted" : "rejected",
          initial, result.mse, result.overlap, result.current_overlap,
          result.inliers, result.information_ratio, result.fine_ms,
          result.reason.c_str(), s.algorithm.c_str(), s.device.c_str());
      if (!result.accepted)
        return std::nullopt;
      return result;
    }
    void commit(std::size_t i, std::size_t h,
                const RegistrationResult &observation)
    {
      const auto begin = Clock::now();
      std::lock_guard<std::mutex> event_lock(event_mutex_);
      Snapshot update;
      {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        if (faulted_ || i >= snapshot_.frames.size() || h >= i ||
            !eligible(snapshot_.frames[i].stamp_ns, snapshot_.frames[i].odom_pose,
                      h) ||
            (last_loop_ && (i <= *last_loop_ ||
                            i - *last_loop_ < static_cast<std::size_t>(
                                                  settings_.loop_min_interval))))
          return;
        try
        {
          gtsam::NonlinearFactorGraph factors;
          factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
              h, i, gtsam::Pose3(observation.transform), loop_));
          gtsam::ISAM2UpdateParams parameters;
          parameters.force_relinearize = true;
          parameters.forceFullSolve = true;
          isam_.update(factors, gtsam::Values{}, parameters);
          for (int k = 0; k < 3; ++k)
            isam_.update(gtsam::NonlinearFactorGraph{}, gtsam::Values{},
                         parameters);
          const auto estimate = isam_.calculateEstimate();
          for (std::size_t j = 0; j < snapshot_.frames.size(); ++j)
            snapshot_.frames[j].map_pose =
                Eigen::Isometry3d(estimate.at<gtsam::Pose3>(j).matrix());
        }
        catch (...)
        {
          faulted_ = true;
          throw;
        }
        snapshot_.loops.emplace_back(h, i);
        last_loop_ = i;
        const auto &latest = snapshot_.frames.back();
        snapshot_.map_from_odom = latest.map_pose * latest.odom_pose.inverse();
        ++snapshot_.revision;
        update = snapshot_;
      }
      notify(update, true);
      log(LogLevel::Info,
          "Loop %zu -> %zu accepted: GICP mse %.4f overlap %.3f graph=%.1f ms "
          "latest=%zu",
          h, i, observation.mse, observation.overlap, milliseconds(begin),
          update.frames.size() - 1);
    }
    void enqueue(Task task)
    {
      task.enqueued = Clock::now();
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (tasks_.size() >= settings_.registration_queue_capacity)
        {
          tasks_.pop_front();
          ++dropped_;
          log(LogLevel::Info,
              "Registration queue full: capacity=%zu dropped_tasks=%zu "
              "(keyframes retained)",
              settings_.registration_queue_capacity, dropped_);
        }
        tasks_.push_back(std::move(task));
      }
      queue_cv_.notify_one();
    }
    void worker()
    {
      while (true)
      {
        Task task;
        {
          std::unique_lock<std::mutex> lock(queue_mutex_);
          queue_cv_.wait(lock, [this]
                         { return stopping_ || !tasks_.empty(); });
          if (stopping_)
            return;
          task = std::move(tasks_.front());
          tasks_.pop_front();
          busy_ = true;
        }
        const auto begin = Clock::now();
        try
        {
          for (const auto &c : task.candidates)
          {
            if (faulted_)
              break;
            {
              std::lock_guard<std::mutex> lock(graph_mutex_);
              if (!eligible(snapshot_.frames[task.index].stamp_ns,
                            snapshot_.frames[task.index].odom_pose, c.historical))
                continue;
              if (last_loop_ &&
                  (task.index <= *last_loop_ ||
                   task.index - *last_loop_ <
                       static_cast<std::size_t>(settings_.loop_min_interval)))
                break;
            }
            const auto result = verify(task, c);
            if (result)
            {
              commit(task.index, c.historical, *result);
              break;
            }
            if (milliseconds(begin) > settings_.registration_budget_ms)
              break;
          }
        }
        catch (const std::exception &e)
        {
          log(LogLevel::Error, "Registration task %zu failed: %s", task.index,
              e.what());
        }
        log(LogLevel::Info,
            "Registration timing frame=%zu queue_wait=%.1f ms work=%.1f ms",
            task.index,
            std::chrono::duration<double, std::milli>(begin - task.enqueued)
                .count(),
            milliseconds(begin));
        {
          std::lock_guard<std::mutex> lock(queue_mutex_);
          busy_ = false;
        }
        idle_cv_.notify_all();
      }
    }

  private:
    Settings settings_;
    Callbacks callbacks_;
    std::mutex input_mutex_, event_mutex_;
    mutable std::mutex graph_mutex_;
    Snapshot snapshot_;
    SubmapWindow source_;
    struct Descriptor
    {
      Eigen::MatrixXd context, key;
    };
    std::vector<Descriptor> descriptors_;
    std::optional<std::uint64_t> last_id_;
    std::optional<std::int64_t> first_stamp_, last_stamp_;
    std::optional<std::size_t> last_loop_;
    Clock::time_point last_ingest_log_{};
    gtsam::ISAM2 isam_;
    gtsam::noiseModel::Diagonal::shared_ptr prior_, odometry_;
    gtsam::noiseModel::Base::shared_ptr loop_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_, idle_cv_;
    std::deque<Task> tasks_;
    bool busy_ = false;
    std::size_t dropped_ = 0;
    std::atomic<bool> stopping_{false}, faulted_{false};
    std::thread worker_;
  };

  Backend::Backend(Settings settings, Callbacks callbacks)
      : impl_(std::make_unique<Impl>(std::move(settings), std::move(callbacks)))
  {
  }
  Backend::~Backend() = default;
  IngestResult Backend::ingest(const Keyframe &keyframe)
  {
    return impl_->ingest(keyframe);
  }
  Snapshot Backend::snapshot() const { return impl_->snapshot(); }
  void Backend::wait() { impl_->wait(); }
  std::size_t Backend::saveMap(const std::string &path, double voxel_size)
  {
    wait();
    const auto state = snapshot();
    std::vector<OptimizedMapFrame> frames;
    frames.reserve(state.frames.size());
    for (const auto &f : state.frames)
      frames.push_back({f.map_pose, f.cloud});
    return writeOptimizedMap(frames, path, voxel_size);
  }
} // namespace rpgo
