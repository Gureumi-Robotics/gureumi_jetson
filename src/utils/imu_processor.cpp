//
// Created by jinsung on 12/13/26.
//

#include "../../include/utils/imu_processor.h"

sensor_msgs::msg::Imu imu_processor::correct_gyro_y(
    const sensor_msgs::msg::Imu &imu,
    bool is_moving
) {
    // 1분간 측정한 정지 상태의 Y축 각속도 평균
    constexpr double gyro_y_bias_rad_s = 0.008462;

    // 원본 IMU 데이터 복사
    auto corrected_imu = imu;

    // 주행 중에는 오차 보정, 정지 중에는 0으로 설정
    corrected_imu.angular_velocity.y = is_moving ? imu.angular_velocity.y - gyro_y_bias_rad_s : 0.0;

    return corrected_imu;
}
