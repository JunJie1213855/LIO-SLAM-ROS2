#include "SE3_LIO.h"
#include "common/lio_diagnostics.hpp"

#include <memory>
#include <filesystem>
#include <iostream>
#include <iomanip>

namespace se3_lio::pipeline {

SE3_LIO::SE3_LIO(const SE3_LIO_Config &_config) : config_(_config),
    voxelizer_(config_.adaptive_voxelization, config_.downsample_resolution) {
    state_predictor_.setIMUNoise(config_.gyr_noise, config_.acc_noise, config_.bg_noise,
                                 config_.ba_noise);
    state_predictor_.setLiDARNoise(config_.lidar_range_noise, config_.lidar_angle_noise);
    state_predictor_.setVerbose(config_.verbose);

    se3_lio::ManageMapConfig manage_map_config;
    manage_map_config.resolution = config_.voxel_map_resolution;
    manage_map_config.max_layer = config_.voxel_map_max_layer;
    manage_map_config.layer_size = config_.voxel_map_layer_size;
    manage_map_config.max_point_size = config_.voxel_map_max_point_size;
    manage_map_config.plane_thres = config_.voxel_map_plane_thres;
    manage_map_config.map_sliding_en = config_.voxel_map_sliding_en;
    manage_map_config.sliding_thresh = config_.voxel_map_sliding_thresh;
    manage_map_config.half_map_size = config_.voxel_map_half_size;
    manage_map_config.verbose = config_.verbose;

    map_manager_ = std::make_shared<se3_lio::ManageMap>(manage_map_config);

    state_updater_ = se3_lio::StateUpdate(config_.max_iter);
    state_updater_.setManageMapConfig(manage_map_config);
    state_updater_.setMap(map_manager_);
    if (config_.diagnostics_enabled) {
        const auto path = std::filesystem::absolute(config_.diagnostics_csv_path);
        std::filesystem::create_directories(path.parent_path());
        filter_diagnostics_ = std::make_shared<lio_debug::Recorder>(path.string());
        state_updater_.setFilterDiagnostics(filter_diagnostics_);
        std::clog << "Filter diagnostics CSV: " << path.string() << " (LiDAR observations)\n";
        const auto sampling_path = config_.sampling_csv_path.empty()
            ? path.parent_path() / (path.stem().string() + "_sampling.csv")
            : std::filesystem::absolute(config_.sampling_csv_path);
        if (sampling_path == path)
            throw std::invalid_argument("sampling and filter CSV paths must differ");
        std::filesystem::create_directories(sampling_path.parent_path());
        sampling_diagnostics_ = std::make_shared<std::ofstream>(sampling_path);
        if (!*sampling_diagnostics_) throw std::runtime_error("cannot open sampling CSV");
        *sampling_diagnostics_ << std::setprecision(17)
            << "stamp,adaptive_enabled,raw_points,probe_points,sampled_points,leaf_size_m,"
               "median_range_m,scale_indicator_m,target_points,probe_count_error,update_applied\n";
        std::clog << "Sampling diagnostics CSV: " << sampling_path.string() << '\n';
    }
    std::clog << "Adaptive voxelization: " << (config_.adaptive_voxelization.enable ? "on" : "off") << '\n';
}

void SE3_LIO::writeSamplingDiagnostics() {
    if (!sampling_diagnostics_) return;
    const auto &s = sampling_stats_;
    *sampling_diagnostics_ << state_.stamp << ',' << config_.adaptive_voxelization.enable << ','
        << s.raw_points << ',' << s.probe_points << ',' << s.sampled_points << ','
        << s.leaf_size << ',' << s.median_range << ',' << s.scale_indicator << ','
        << s.setpoint << ',' << s.tracking_error << ',' << state_updater_.isValid() << '\n';
    sampling_diagnostics_->flush();
    if (!*sampling_diagnostics_) {
        std::cerr << "Sampling diagnostics disabled: CSV write failed\n";
        sampling_diagnostics_.reset();
    }
}

void SE3_LIO::writeFilterDiagnostics(const State &prediction) {
    if (!filter_diagnostics_) return;
    try {
        lio_debug::PoseState before, after;
        before.pos = prediction.pos();
        before.rot = Eigen::Quaterniond(prediction.rot());
        after.pos = state_.pos();
        after.rot = Eigen::Quaterniond(state_.rot());
        // SE(3)-LIO uses right-local translation perturbations. Transport only
        // translation to world so all three CSVs report the same covariance axes.
        Eigen::Matrix<double, 6, 6> transport = Eigen::Matrix<double, 6, 6>::Identity();
        transport.block<3, 3>(0, 0) = state_.rot();
        const Eigen::Matrix<double, 6, 6> P_world =
            transport * state_.pose_cov() * transport.transpose();
        filter_diagnostics_->write(state_.stamp, before, after, P_world,
                                    state_updater_.isValid());
        filter_diagnostics_->flush();
    } catch (const std::exception &error) {
        std::cerr << "Filter diagnostics disabled: " << error.what() << '\n';
        filter_diagnostics_.reset();
        state_updater_.setFilterDiagnostics(nullptr);
    }
}

void SE3_LIO::estimatePose(MeasurementPtr &_measurement_ptr) {
    state_predictor_.setState(state_);
    state_predictor_.setMeasurement(_measurement_ptr);
    state_ = state_predictor_.predictState();
    state_predictor_.undistortCloud();

    if (!state_predictor_.isValid()) return;

    _measurement_ptr->raw_lidar = _measurement_ptr->lidar;
    sampling_stats_ = voxelizer_.process(_measurement_ptr->lidar, state_.stamp);

    state_predictor_.calculateUndistCloudCov(_measurement_ptr->lidar);

    state_updater_.setState(state_);
    state_updater_.setMeasurement(_measurement_ptr);
    const State diagnostics_prediction = state_;
    if (filter_diagnostics_) filter_diagnostics_->begin(state_.covariance, 6);
    state_ = state_updater_.updateState();
    writeFilterDiagnostics(diagnostics_prediction);
    writeSamplingDiagnostics();

    map_manager_->setState(state_);
    map_manager_->setMeasurement(_measurement_ptr->lidar);
    map_manager_->updateMap();
}

void SE3_LIO::estimatePoseWithGPS_v2(MeasurementPtr &_measurement_ptr) {
    state_predictor_.setState(state_);
    state_predictor_.setMeasurement(_measurement_ptr);
    state_ = state_predictor_.predictState();
    state_predictor_.undistortCloud();

    if (!state_predictor_.isValid()) return;

    sampling_stats_ = voxelizer_.process(_measurement_ptr->lidar, state_.stamp);

    state_predictor_.calculateUndistCloudCov(_measurement_ptr->lidar);

    state_updater_.setState(state_);
    state_updater_.setMeasurement(_measurement_ptr);
    const State diagnostics_prediction = state_;
    if (filter_diagnostics_) filter_diagnostics_->begin(state_.covariance, 6);
    state_ = state_updater_.updateState_v2();
    writeFilterDiagnostics(diagnostics_prediction);
    writeSamplingDiagnostics();

    map_manager_->setState(state_);
    map_manager_->setMeasurement(_measurement_ptr->lidar);
    map_manager_->updateMap();
}

}  // namespace se3_lio::pipeline
