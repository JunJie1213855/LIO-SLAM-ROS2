#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <iomanip>
#include <mutex>
#include <string>
#include <thread>

#include "common/data_type.h"

namespace se3_lio::synchronizer {

class MeasurementSynchronizer {
public:
    MeasurementSynchronizer();
    ~MeasurementSynchronizer();

    // IMU 和 Lidar 数据保存到队列中
    void addIMU(const IMU &_imu);
    void addLiDAR(const LiDAR &_lidar);

    // 获取测量数据队列的队头数据
    MeasurementPtr getSyncedMeasurement();

    void pause() { pause_ = true; }
    void resume() { pause_ = false; }

private:
    std::mutex mutex_;

    // 同步线程
    std::thread sync_thread_;
    std::atomic<bool> running_;

    bool pause_ = false;

    // imu 和 lidar 点云数据
    std::deque<IMU> imu_queue_;
    std::deque<LiDAR> lidar_queue_;

    // 测量队列
    std::deque<Measurement> synced_queue_;

    int sync_status_;
    bool lidar_pushed_ = false;

    double last_imu_time_ = 0.0;

    // imu 和 lidar 数据同步
    void synchronizeIMULiDAR();
};

}  // namespace se3_lio::synchronizer
