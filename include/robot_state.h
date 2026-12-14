//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ROBOT_STATE_H
#define GUREUMI_JETSON_ROBOT_STATE_H
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/int32.hpp>
#include <sllidar_ros2/msg/lidar_health.hpp>

#include "device/device_dto.h"
#include "drive/drive_dto.h"
#include "drive/ekf_wheel_input.h"
#include "sensor/lidar/lidar_dto.h"
#include "sensor/camera/imu_dto.h"
#include "sensor/camera/imu_data.h"
#include "sensor/camera/lrm_dto.h"

class robot_state {
public:
    // [DeviceDTO]
    DeviceDTO to_device_dto() const;

    // [DriveDTO]
    DriveDTO to_drive_dto() const;

    // [LidarDTO]
    LidarDTO to_lidar_dto() const;
    // [LrmDTO]
    LrmDTO to_lrm_dto() const;

    // [IMU] 첫 측정값 수신 전에는 빈 결과를 반환한다.
    std::optional<ImuDTO> to_imu_dto() const;

    std::string get_mode() const;

    void set_mode(const std::string &mode);

    // [Drive]
    void update_encoder_data(
        std::uint16_t left_encoder_count,
        std::uint16_t right_encoder_count,
        std::uint32_t stm32_timestamp_ms
    );

    void add_distance_m(double distance);

    void set_total_distance_m(double distance);

    void set_wheel_speeds(
        double left_speed_m_s,
        double right_speed_m_s
    );

    EkfWheelInput get_ekf_wheel_input() const;

    // [STM32]
    void record_stm32_heartbeat();

    void check_stm32_timeout();

    // [LiDAR] - lidar_connected
    void update_lidar_state(bool lidar_connected);

    // [Lidar] - lidar_status
    void update_lidar_health(const sllidar_ros2::msg::LidarHealth &msg);

    // 라이다 측정 데이터 갱신
    void update_lidar_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);

    // [Camera] camera-status update
    void update_camera_state(bool camera_connected);

    void update_diagnostic_status(int temperature_status);

    // [Camera] - LRM
    void update_lrm_distance(int lrm_distance_mm);

    // [IMU]
    void update_imu_data(const sensor_msgs::msg::Imu &imu);

    ImuData get_imu_data() const;

    // [Drive]
    std::atomic<bool> is_moving_ = false;

private:
    // [Device]
    // 추가 코드: 로봇의 현재 상태와 초기값
    int jetson_status_ = 1;
    int stm32_status_ = 0;
    // [Drive]
    // drive
    mutable std::mutex ekf_wheel_mutex_;
    EkfWheelInput ekf_wheel_input_;
    std::uint16_t left_encoder_count_ = 0;
    std::uint16_t right_encoder_count_ = 0;
    std::uint32_t stm32_timestamp_ms_ = 0;
    std::string drive_mode_ = "manual";
    double total_distance_m_ = 0.0;
    double left_speed_m_s_ = 0.0;
    double right_speed_m_s_ = 0.0;

    // [LiDAR]
    // lidar
    std::atomic<bool> lidar_connected_ = false;
    std::atomic<int> lidar_status_ = -1;
    std::atomic<int> lidar_error_code_ = -1;
    // [Lidar] 원본 측정 데이터 저장 및 동시 접근 보호
    mutable std::mutex lidar_scan_mutex_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr lidar_scan_;
    // [Camera]
    std::atomic<bool> camera_connected_ = false;
    std::atomic<int> camera_temperature_status_ = 3;
    std::atomic<int> lrm_distance_mm_ = 0;

    // [IMU]
    // imu
    mutable std::mutex imu_mutex_;
    ImuData imu_data_;
    bool imu_received_ = false;

    // [STM32]
    // stm32
    std::chrono::steady_clock::time_point last_stm32_heartbeat_{};
};


#endif //GUREUMI_JETSON_ROBOT_STATE_H
