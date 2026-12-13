//
// Created by jinsung on 12/9/26.
//

#include "../include/robot_state.h"

#include "../include/utils/encoder_math.h"
#include "../include/utils/imu_processor.h"

// [Device]
DeviceDTO robot_state::to_device_dto() const {
    DeviceDTO deviceDTO{};
    deviceDTO.jetson_status = jetson_status_;
    deviceDTO.stm32_status = stm32_status_;
    deviceDTO.lidar_connected = lidar_connected_;
    deviceDTO.lidar_status = lidar_status_;
    deviceDTO.lidar_error_code = lidar_error_code_;
    deviceDTO.mode = mode_;
    deviceDTO.total_distance_m = total_distance_m_;
    deviceDTO.left_speed_m_s = left_speed_m_s_;
    deviceDTO.right_speed_m_s = right_speed_m_s_;

    return deviceDTO;
}

std::string robot_state::get_mode() const {
    return mode_;
}

void robot_state::set_mode(const std::string &mode) {
    mode_ = mode;
}

// [Drive]
void robot_state::add_distance_m(double distance) {
    total_distance_m_ += distance;
}

void robot_state::set_total_distance_m(double distance) {
    total_distance_m_ = distance;
}

void robot_state::set_wheel_speeds(double left_speed, double right_speed) {
    left_speed_m_s_ = left_speed;
    right_speed_m_s_ = right_speed;
    is_moving_ = (left_speed != 0.0 || right_speed != 0.0);

    std::lock_guard lock(ekf_wheel_mutex_);
    ekf_wheel_input_.linear_x_m_s = encoder_math::calculate_linear_speed(left_speed, right_speed);

    // jetson에서 속도를 저장한 시각을 나노초로 기록
    ekf_wheel_input_.received_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
    ++ekf_wheel_input_.sequence;
}

EkfWheelInput robot_state::get_ekf_wheel_input() const {
    std::lock_guard lock(ekf_wheel_mutex_);
    return ekf_wheel_input_;
}

// [STM32]
void robot_state::record_stm32_heartbeat() {
    last_stm32_heartbeat_ = std::chrono::steady_clock::now();
    stm32_status_ = 1;
}

void robot_state::check_stm32_timeout() {
    const auto elapsed = std::chrono::steady_clock::now() - last_stm32_heartbeat_;
    if (stm32_status_ == 1 && elapsed >= std::chrono::seconds(5)) {
        stm32_status_ = 0;
    }
}

// [LiDAR]
void robot_state::update_lidar_state(bool lidar_connected) {
    lidar_connected_ = lidar_connected;
}

void robot_state::read_lidar_health(const sllidar_ros2::msg::LidarHealth &health_msg) {
    lidar_status_ = health_msg.status;
    lidar_error_code_ = health_msg.error_code;
}

// [IMU]
void robot_state::update_imu_data(const sensor_msgs::msg::Imu &imu) {
    std::lock_guard lock(imu_mutex_);
    // 원본 저장
    imu_data_.raw_imu = imu;

    // 보정후 저장
    imu_data_.corrected_imu = imu_processor::correct_gyro_y(imu, is_moving_.load());
}

ImuData robot_state::get_imu_data() const {
    std::lock_guard lock(imu_mutex_);
    return imu_data_;
}
