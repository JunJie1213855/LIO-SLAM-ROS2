#include "measurement_synchronizer.h"

namespace se3_lio::synchronizer {

// 初始化直接开启同步线程
MeasurementSynchronizer::MeasurementSynchronizer() : running_(true), sync_status_(false) {
    sync_thread_ = std::thread(&MeasurementSynchronizer::synchronizeIMULiDAR, this);
};

MeasurementSynchronizer::~MeasurementSynchronizer() {
    running_ = false;
    if (sync_thread_.joinable()) {
        sync_thread_.join();
    }
};

void MeasurementSynchronizer::addIMU(const IMU &_imu) {
    std::lock_guard<std::mutex> lock(mutex_);
    imu_queue_.push_back(_imu);
    last_imu_time_ = _imu.header.timestamp;
};

void MeasurementSynchronizer::addLiDAR(const LiDAR &_lidar) {
    std::lock_guard<std::mutex> lock(mutex_);
    lidar_queue_.push_back(_lidar);
};

MeasurementPtr MeasurementSynchronizer::getSyncedMeasurement() {
    MeasurementPtr measurement_ptr(new Measurement());

    // Guard the whole access: the sync thread push_back()s under the same mutex.
    std::lock_guard<std::mutex> lock(mutex_);

    if (synced_queue_.empty()) {
        measurement_ptr->is_synced = false;
        return measurement_ptr;
    }

    *measurement_ptr = synced_queue_.front();
    measurement_ptr->is_synced = true;
    synced_queue_.pop_front();

    return measurement_ptr;
};

// imu 和 lidar 数据同步
void MeasurementSynchronizer::synchronizeIMULiDAR() {
    Measurement measurement;
    double lidar_end_time = 0;

    while (running_) {
        // Sleep before locking so producers (addIMU/addLiDAR) can acquire the
        // mutex; this also avoids busy-spinning on the early `continue` paths.
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        // Guard concurrent access to imu_queue_/lidar_queue_ shared with the
        // sensor callbacks; released at the end of each loop iteration.
        std::lock_guard<std::mutex> lock(mutex_);

        // 数据源头非空验证
        if (imu_queue_.empty() || lidar_queue_.empty()) {
            continue;
        }

        if (!lidar_pushed_) {
            // 获取一帧 lidar 点云数据
            LiDAR lidar_in = lidar_queue_.front();
            // 获取该帧点云整体的结束时间
            lidar_end_time = lidar_in.header.timestamp + lidar_in.points.back().timestamp;
            measurement.lidar = lidar_in;

            lidar_pushed_ = true;
        }

        // 如果当前最后一个 imu 输入时间小于 lidar 结束时间，无法做 lidar 最后一个三维点数据的去畸变，所以等待数据
        if (last_imu_time_ < lidar_end_time) {
            continue;
        }
        // 如果第一个 imu 数据比当前帧 lidar 数据的最后一个三维点数据还要大，说明这帧已经处理完了无法做畸变了
        if (imu_queue_.front().header.timestamp >= lidar_end_time) {
            // No IMU data before the end of LiDAR scan
            lidar_queue_.pop_front();
            lidar_pushed_ = false;
            continue;
        }

        // 收集小于 lidar 结束点时间内的 imu 数据
        std::vector<IMU> imu_in;
        while (!imu_queue_.empty() && imu_queue_.front().header.timestamp < lidar_end_time) {
            imu_in.push_back(imu_queue_.front());
            imu_queue_.pop_front();
        }

        // 如果收集的 imu 数据一个都没有，等待数据，重新收集
        if (imu_in.empty()) {
            continue;
        }

        measurement.imu = imu_in;

        // 弹出要处理的帧
        lidar_queue_.pop_front();
        lidar_pushed_ = false;

        // 收集测量数据
        synced_queue_.push_back(measurement);
    }
}

}  // namespace se3_lio::synchronizer
