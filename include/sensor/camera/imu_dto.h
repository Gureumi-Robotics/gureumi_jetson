#ifndef GUREUMI_JETSON_IMU_DTO_H
#define GUREUMI_JETSON_IMU_DTO_H

#include <string>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// [IMU] Gemini 335 원본 측정 데이터
struct ImuDTO {
    std::string data_type;
    std::string device_id;

    // 측정 시각 (sec, nanosec)
    builtin_interfaces::msg::Time stamp;

    // 3축 각속도 (rad/s)
    geometry_msgs::msg::Vector3 angular_velocity;

    // 3축 가속도 (m/s²)
    geometry_msgs::msg::Vector3 linear_acceleration;
};

#endif // GUREUMI_JETSON_IMU_DTO_H
