//
// Created by jinsung on 12/5/26.
//

#ifndef GUREUMI_JETSON_ROBOT_PUBLISHER_H
#define GUREUMI_JETSON_ROBOT_PUBLISHER_H

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "../robot_state.h"

class robot_publisher {
public:
    // [ROS 2]
    explicit robot_publisher(rclcpp::Node &node, const robot_state &robot_state);

    // [IMU]
    void publish_corrected_imu(const sensor_msgs::msg::Imu &imu) const;

private:
    // [ROS 2]
    rclcpp::Node &node_;
    const robot_state &robot_state_;

    // [Wheel] - Publisher
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr wheel_velocity_publisher_;

    // [IMU] - Publisher
    // 보정된 IMU 메시지 발행기
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr corrected_imu_publisher_;

    // [IMU] - Timer
    rclcpp::TimerBase::SharedPtr imu_publish_timer_;
    builtin_interfaces::msg::Time last_imu_stamp_{};

    // [Wheel] - Timer
    // wheel 타이머
    rclcpp::TimerBase::SharedPtr wheel_publish_timer_;
    std::uint64_t last_wheel_sequence_ = 0;
};

#endif //GUREUMI_JETSON_ROBOT_PUBLISHER_H
