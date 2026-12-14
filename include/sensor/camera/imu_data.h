#ifndef GUREUMI_JETSON_IMU_DATA_H
#define GUREUMI_JETSON_IMU_DATA_H

#include <sensor_msgs/msg/imu.hpp>

// Jetson 내부 보정 및 ROS 2 발행용 (서버 전송용 아님)
// 원본과 자이로 Y축 보정값을 저장하고 보정된 메시지를 /imu/corrected로 발행한다.
struct ImuData {
    sensor_msgs::msg::Imu raw_imu; // 원본
    sensor_msgs::msg::Imu corrected_imu; // 자이로 Y축 보정값
};

#endif // GUREUMI_JETSON_IMU_DATA_H
