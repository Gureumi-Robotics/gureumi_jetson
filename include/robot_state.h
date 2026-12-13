//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ROBOT_STATE_H
#define GUREUMI_JETSON_ROBOT_STATE_H
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <sensor_msgs/msg/detail/imu__builder.hpp>
#include <std_msgs/msg/int32.hpp>
#include <sllidar_ros2/msg/lidar_health.hpp>

struct DeviceDTO {
    int jetson_status;
    int stm32_status;
    // 1초 전달 데이터 수신 확인
    bool lidar_connected;
    // 라이다 건강 상태 | 정상(0), 경고(1), 오류(2)
    int lidar_status;
    int lidar_error_code;
    // camera 연결 여부
    bool camera_connected;
    // camera 온도 조회 상태
    int camera_temperature_status;
};

struct DriveDTO {
    // 좌우 바퀴 엔코더 카운트
    std::string drive_mode;
    std::uint16_t left_encoder_count;
    std::uint16_t right_encoder_count;
    std::uint32_t stm32_timestamp_ms;
    double left_speed_m_s;
    double right_speed_m_s;
    double total_distance_m;
};

struct ImuData {
    sensor_msgs::msg::Imu raw_imu; // 원본
    sensor_msgs::msg::Imu corrected_imu; // 추후 =  캘리브레이션 보정후 데이터
};

struct EkfWheelInput {
    double linear_x_m_s = 0.0; // 전후 이동 속도
    std::int64_t received_ns = 0; // 수신 시각
    std::uint64_t sequence = 0; // 데이터 갱신 번호
};


class robot_state {
public:
    // [DeviceDTO]
    DeviceDTO to_device_dto() const;

    // [DriveDTO]
    DriveDTO to_drive_dto() const;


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

    // [Camera] camera-status update
    void update_camera_state(bool camera_connected);

    void update_diagnostic_status(int temperature_status);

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
    // [Camera]
    std::atomic<bool> camera_connected_ = false;
    std::atomic<int> camera_temperature_status_ = 3;

    // [IMU]
    // imu
    mutable std::mutex imu_mutex_;
    ImuData imu_data_;

    // [STM32]
    // stm32
    std::chrono::steady_clock::time_point last_stm32_heartbeat_{};
};


#endif //GUREUMI_JETSON_ROBOT_STATE_H
