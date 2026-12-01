#pragma once

// C++ standard libraries
#include <Eigen/Core>

#include <memory>
#include <fstream>

// Common
#include "common/data_type.h"
#include "common/utils.h"
#include "common/adaptive_voxelizer.h"

// Core
#include "core/map_management.h"
#include "core/state_predict.h"
#include "core/state_update.h"

namespace se3_lio::pipeline {

struct SE3_LIO_Config {
    bool diagnostics_enabled = false;
    std::string diagnostics_csv_path = "/tmp/se3_filter.csv";
    std::string sampling_csv_path;  // empty: derive <diagnostics-stem>_sampling.csv
    double acc_noise = 0.1;
    double gyr_noise = 0.1;
    double bg_noise = 0.0001;
    double ba_noise = 0.0001;

    double lidar_range_noise = 0.02;
    double lidar_angle_noise = 0.15;

    double downsample_resolution = 0.5;
    AdaptiveVoxelizationConfig adaptive_voxelization;

    int max_iter = 4;

    double voxel_map_resolution = 1.0;
    int voxel_map_max_layer = 2;
    std::vector<int> voxel_map_layer_size = {5, 5, 5, 5, 5};
    int voxel_map_max_point_size = 1000;
    float voxel_map_plane_thres = 0.01;

    bool voxel_map_sliding_en = false;
    double voxel_map_sliding_thresh = 8.0;
    int voxel_map_half_size = 50;

    bool verbose = false;
};

class SE3_LIO {
public:
    explicit SE3_LIO(const SE3_LIO_Config &_config);
    SE3_LIO() : config_(){};

    void estimatePose(MeasurementPtr &_measurement_ptr);
    void estimatePoseWithGPS_v2(MeasurementPtr &_measurement_ptr);

    State getState() const { return state_; }

    bool hasDeskewedScan() { return state_predictor_.isValid(); }

    size_t getMapSize() const { return map_manager_ ? map_manager_->mapSize() : 0; }
    std::vector<Plane> getMapPlanes() const {
        return map_manager_ ? map_manager_->getPlanes() : std::vector<Plane>{};
    }

private:
    void writeFilterDiagnostics(const State &prediction);
    void writeSamplingDiagnostics();
    std::shared_ptr<lio_debug::Recorder> filter_diagnostics_;
    std::shared_ptr<std::ofstream> sampling_diagnostics_;
    SE3_LIO_Config config_;
    AdaptiveVoxelizer voxelizer_;
    SamplingStats sampling_stats_;

    MeasurementPtr meas_;
    State state_;

    se3_lio::StatePredict state_predictor_;
    se3_lio::StateUpdate state_updater_;
    std::shared_ptr<se3_lio::ManageMap> map_manager_;
};

}  // namespace se3_lio::pipeline
