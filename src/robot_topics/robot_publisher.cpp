//
// Created by jinsung on 12/5/26.
//

#include "../../include/robot_topics/robot_publisher.h"

robot_publisher::robot_publisher(rclcpp::Node &node) : node_(node) {
    wheel_velocity_publisher_ =
            node_.create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
                "/wheel/velocity",
                10
            );
    // 보정된 IMU 메시지 발행기
    corrected_imu_publisher_ = node_.create_publisher<sensor_msgs::msg::Imu>(
        "/imu/corrected", 10
    );
}

void robot_publisher::publish_wheel_velocity(
    double left_speed_m_s,
    double right_speed_m_s
) const {
    geometry_msgs::msg::TwistWithCovarianceStamped msg{};

    msg.header.stamp = node_.now();
    msg.header.frame_id = "base_link";

    msg.twist.twist.linear.x = (left_speed_m_s + right_speed_m_s) / 2.0;

    msg.twist.covariance[0] = 0.01;
    wheel_velocity_publisher_->publish(msg);
}

void robot_publisher::publish_corrected_imu(
    const sensor_msgs::msg::Imu &imu,
    const bool is_moving
) const {
    // 1분간 측정한 정지 평균을 원본에서 뺌
    constexpr double gyro_y_bias_rad_s = 0.008462;
    const double corrected_y = imu.angular_velocity.y - gyro_y_bias_rad_s;
    auto corrected_imu = imu;
    corrected_imu.angular_velocity.y = is_moving ? corrected_y : 0.0;

    corrected_imu_publisher_->publish(corrected_imu);
}
