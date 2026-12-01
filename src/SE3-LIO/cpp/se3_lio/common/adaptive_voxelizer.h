// Scale/point-count controller adapted from GenZ-LIO's ScaleAwareVoxelizer
// (GNU GPL v2). Retains SE(3)-LIO's nearest-to-voxel-center point selection and
// its single estimation/map cloud, rather than GenZ's centroid/two-cloud scheme.
#pragma once

#include "utils.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <vector>

namespace se3_lio {

struct AdaptiveVoxelizationConfig {
    bool enable = false;
    int window_size = 5;
    double scale_threshold = 30.0;
    int setpoint_exponent = 2;
    int min_points = 1000;
    int max_points = 4000;
    double min_leaf_size = 0.02;
    double max_leaf_size = 1.0;
    double error_sensitivity = 0.1;
    double error_rate_sensitivity = 0.2;
    double p_gain_min = 5e-6;
    double p_gain_max = 5e-5;
    double d_gain_min = 5e-8;
    double d_gain_max = 5e-7;
};

struct SamplingStats {
    std::size_t raw_points = 0;
    std::size_t probe_points = 0;
    std::size_t sampled_points = 0;
    double leaf_size = 0.0;
    double median_range = 0.0;
    double scale_indicator = 0.0;
    double setpoint = 0.0;
    double tracking_error = 0.0;
};

class AdaptiveVoxelizer {
public:
    AdaptiveVoxelizer(const AdaptiveVoxelizationConfig &config = {}, double fixed_leaf = 0.5)
        : config_(config), fixed_leaf_(fixed_leaf) {
        validate();
        reset();
    }

    SamplingStats process(LiDAR &cloud, double stamp) {
        if (!std::isfinite(stamp)) throw std::invalid_argument("non-finite sampling stamp");
        SamplingStats stats;
        stats.raw_points = cloud.points.size();
        stats.leaf_size = config_.enable ? leaf_ : fixed_leaf_;
        if (cloud.points.empty()) return stats;
        if (!config_.enable) {
            downsampleCloud(cloud, fixed_leaf_);
            stats.sampled_points = stats.probe_points = cloud.points.size();
            return stats;
        }

        if (have_previous_stamp_ && stamp <= previous_stamp_) reset();
        LiDAR probe;
        probe.points = cloud.points;
        downsampleCloud(probe, leaf_);
        stats.probe_points = probe.points.size();
        std::vector<double> ranges;
        ranges.reserve(probe.points.size());
        for (const auto &p : probe.points)
            ranges.push_back(p.getVector3fMap().cast<double>().norm());
        auto middle = ranges.begin() + ranges.size() / 2;
        std::nth_element(ranges.begin(), middle, ranges.end());
        stats.median_range = *middle;
        medians_.push_back(stats.median_range);
        median_sum_ += stats.median_range;
        if (medians_.size() > static_cast<std::size_t>(config_.window_size)) {
            median_sum_ -= medians_.front();
            medians_.pop_front();
        }
        stats.scale_indicator = median_sum_ / medians_.size();
        const double scale = std::clamp(stats.scale_indicator / config_.scale_threshold, 0.0, 1.0);
        stats.setpoint = config_.min_points + (config_.max_points-config_.min_points) *
            (1.0 - std::pow(1.0-scale, config_.setpoint_exponent));
        const double dt = have_previous_stamp_ ? std::max(stamp-previous_stamp_, 1e-6) : 0.1;
        const double error = static_cast<double>(stats.probe_points) - stats.setpoint;
        const double derivative = (error-previous_error_) / dt;
        const double e_ratio = std::min(std::abs(error)/(stats.setpoint*config_.error_sensitivity), 1.0);
        const double d_ratio = std::min(std::abs(derivative)/(stats.setpoint*config_.error_rate_sensitivity/dt), 1.0);
        const double kp = config_.p_gain_min + (config_.p_gain_max-config_.p_gain_min)*std::sqrt(scale*e_ratio);
        const double kd = config_.d_gain_min + (config_.d_gain_max-config_.d_gain_min)*std::sqrt(scale*d_ratio);
        leaf_ = std::clamp(leaf_+kp*error+kd*derivative, config_.min_leaf_size, config_.max_leaf_size);
        previous_error_ = stats.tracking_error = error;
        previous_stamp_ = stamp;
        have_previous_stamp_ = true;
        downsampleCloud(cloud, leaf_);
        stats.sampled_points = cloud.points.size();
        stats.leaf_size = leaf_;
        return stats;
    }

private:
    void validate() const {
        auto positive = [](double x) { return std::isfinite(x) && x > 0; };
        auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0; };
        if (!positive(fixed_leaf_) || config_.window_size < 1 || config_.min_points < 1 ||
            config_.max_points < config_.min_points || config_.setpoint_exponent < 2 ||
            !positive(config_.scale_threshold) || !positive(config_.min_leaf_size) ||
            !positive(config_.max_leaf_size) || config_.max_leaf_size < config_.min_leaf_size ||
            !positive(config_.error_sensitivity) || !positive(config_.error_rate_sensitivity) ||
            !nonnegative(config_.p_gain_min) || !nonnegative(config_.p_gain_max) ||
            config_.p_gain_min > config_.p_gain_max || !nonnegative(config_.d_gain_min) ||
            !nonnegative(config_.d_gain_max) || config_.d_gain_min > config_.d_gain_max)
            throw std::invalid_argument("invalid downsample/adaptive_voxelization parameters");
    }
    void reset() {
        leaf_ = std::clamp(fixed_leaf_, config_.min_leaf_size, config_.max_leaf_size);
        medians_.clear();
        median_sum_ = previous_error_ = previous_stamp_ = 0.0;
        have_previous_stamp_ = false;
    }
    AdaptiveVoxelizationConfig config_;
    double fixed_leaf_, leaf_;
    std::deque<double> medians_;
    double median_sum_ = 0.0, previous_error_ = 0.0, previous_stamp_ = 0.0;
    bool have_previous_stamp_ = false;
};
}  // namespace se3_lio
