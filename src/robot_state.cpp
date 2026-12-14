//
// Created by jinsung on 12/9/26.
//

#include "../include/robot_state.h"

#include "../include/sensor/camera/lrm_dto.h"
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
    deviceDTO.camera_connected = camera_connected_;
    deviceDTO.camera_temperature_status = camera_temperature_status_;
    return deviceDTO;
}

// [DRIVE]
DriveDTO robot_state::to_drive_dto() const {
    DriveDTO driveDTO{};
    driveDTO.drive_mode = drive_mode_;
    driveDTO.total_distance_m = total_distance_m_;
    driveDTO.left_speed_m_s = left_speed_m_s_;
    driveDTO.right_speed_m_s = right_speed_m_s_;
    driveDTO.left_encoder_count = left_encoder_count_;
    driveDTO.right_encoder_count = right_encoder_count_;
    driveDTO.stm32_timestamp_ms = stm32_timestamp_ms_;
    return driveDTO;
}

// [LiDAR]
LidarDTO robot_state::to_lidar_dto() const {
    LidarDTO dto{};
    dto.data_type = "scan";
    dto.device_id = "lidar_01";
    dto.lidar_connected = lidar_connected_;
    dto.lidar_status = lidar_status_;
    {
        std::lock_guard lock(lidar_scan_mutex_);
        dto.scan = lidar_scan_;
    }
    return dto;
}

// [LRM]
LrmDTO robot_state::to_lrm_dto() const {
    LrmDTO dto{};
    dto.data_type = "lrm";
    dto.device_id = "depth_camera_01";
    dto.lrm_distance_mm_ = lrm_distance_mm_;
    return dto;
}

// [IMU] 서버에는 보정 전 측정값만 전달한다.
std::optional<ImuDTO> robot_state::to_imu_dto() const {
    std::lock_guard lock(imu_mutex_);
    if (!imu_received_) {
        return std::nullopt;
    }

    const auto &raw = imu_data_.raw_imu;
    ImuDTO dto;
    dto.data_type = "imu";
    dto.device_id = "depth_camera_01";
    dto.stamp = raw.header.stamp;
    dto.angular_velocity = raw.angular_velocity;
    dto.linear_acceleration = raw.linear_acceleration;
    return dto;
}

std::string robot_state::get_mode() const {
    return drive_mode_;
}

void robot_state::set_mode(const std::string &mode) {
    drive_mode_ = mode;
}

void robot_state::update_encoder_data(
    const std::uint16_t left_encoder_count,
    const std::uint16_t right_encoder_count,
    const std::uint32_t stm32_timestamp_ms
) {
    left_encoder_count_ = left_encoder_count;
    right_encoder_count_ = right_encoder_count;
    stm32_timestamp_ms_ = stm32_timestamp_ms;
}

// [Drive]
void robot_state::add_distance_m(const double distance) {
    total_distance_m_ += distance;
}

void robot_state::set_total_distance_m(const double distance) {
    total_distance_m_ = distance;
}

void robot_state::set_wheel_speeds(const double left_speed, const double right_speed) {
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
void robot_state::update_lidar_state(const bool lidar_connected) {
    lidar_connected_ = lidar_connected;
}

void robot_state::update_lidar_health(const sllidar_ros2::msg::LidarHealth &health_msg) {
    lidar_status_ = health_msg.status;
    lidar_error_code_ = health_msg.error_code;
}

// 최신 라이다 측정 메시지 저장
void robot_state::update_lidar_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
    std::lock_guard lock(lidar_scan_mutex_);
    lidar_scan_ = std::move(scan);
}

// [Camera] - connected
void robot_state::update_camera_state(const bool camera_connected) {
    camera_connected_ = camera_connected;
}

void robot_state::update_diagnostic_status(const int temperature_status) {
    camera_temperature_status_ = temperature_status;
}

void robot_state::update_lrm_distance(const int lrm_distance) {
    lrm_distance_mm_ = lrm_distance;
}

// [IMU]
void robot_state::update_imu_data(const sensor_msgs::msg::Imu &imu) {
    std::lock_guard lock(imu_mutex_);
    // 원본 저장
    imu_data_.raw_imu = imu;
    imu_received_ = true;

    // 보정후 저장
    imu_data_.corrected_imu = imu_processor::correct_gyro_y(imu, is_moving_.load());
}

ImuData robot_state::get_imu_data() const {
    std::lock_guard lock(imu_mutex_);
    return imu_data_;
}
