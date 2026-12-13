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
    std::string mode;
    // 1초 전달 데이터 수신 확인
    bool lidar_connected;
    // 라이다 건강 상태 | 정상(0), 경고(1), 오류(2)
    int lidar_status;
    int lidar_error_code;

    double total_distance_m;
    double left_speed_m_s;
    double right_speed_m_s;
};

struct ImuData {
    sensor_msgs::msg::Imu raw_imu; // 원본
    sensor_msgs::msg::Imu corrected_imu; // 추후 =  캘리브레이션 보정후 데이터
};

struct EkfWheelInput {
    double linear_x_m_s = 0.0;       // 전후 이동 속도
    std::int64_t received_ns = 0;    // 수신 시각
    std::uint64_t sequence = 0;      // 데이터 갱신 번호
};


class robot_state {
public:
    // [Device]
    DeviceDTO to_device_dto() const;


    std::string get_mode() const;

    void set_mode(const std::string &mode);

    // [Drive]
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
    void read_lidar_health(const sllidar_ros2::msg::LidarHealth &msg);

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
    std::string mode_ = "manual";

    // [Drive]
    // drive
    mutable std::mutex ekf_wheel_mutex_;
    EkfWheelInput ekf_wheel_input_;
    double total_distance_m_ = 0.0;
    double left_speed_m_s_ = 0.0;
    double right_speed_m_s_ = 0.0;

    // [LiDAR]
    // lidar
    std::atomic<bool> lidar_connected_ = false;
    std::atomic<int> lidar_status_ = -1;
    std::atomic<int> lidar_error_code_ = -1;

    // [IMU]
    // imu
    mutable std::mutex imu_mutex_;
    ImuData imu_data_;

    // [STM32]
    // stm32
    std::chrono::steady_clock::time_point last_stm32_heartbeat_{};
};


#endif //GUREUMI_JETSON_ROBOT_STATE_H
