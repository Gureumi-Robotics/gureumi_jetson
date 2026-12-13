//
// Created by jinsung on 12/5/26.
//

#include "../../include/robot_topics/robot_publisher.h"

robot_publisher::robot_publisher(rclcpp::Node &node, const robot_state &robot_state) : node_(node),
    robot_state_(robot_state) {
    wheel_velocity_publisher_ =
            node_.create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
                "/wheel/velocity",
                10
            );
    // 보정된 IMU 메시지 발행기
    corrected_imu_publisher_ = node_.create_publisher<sensor_msgs::msg::Imu>(
        "/imu/corrected", 10
    );
    imu_publish_timer_ = node_.create_wall_timer(
        std::chrono::milliseconds(5),
        [this]() {
            const ImuData imu_data = robot_state_.get_imu_data();
            if (last_imu_stamp_ == imu_data.corrected_imu.header.stamp) {
                return;
            }
            // 보정된 IMU 말행
            publish_corrected_imu(imu_data.corrected_imu);
            // 마지막 측정시간 저장
            last_imu_stamp_ = imu_data.corrected_imu.header.stamp;
        });
    wheel_publish_timer_ = node.create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() {
            const EkfWheelInput wheel = robot_state_.get_ekf_wheel_input();
            if (last_wheel_sequence_ == wheel.sequence) {
                return;
            }
            geometry_msgs::msg::TwistWithCovarianceStamped msg{};
            msg.header.stamp = rclcpp::Time(wheel.received_ns);
            msg.header.frame_id = "base_link";
            msg.twist.twist.linear.x = wheel.linear_x_m_s;
            msg.twist.covariance[0] = 0.01;

            // 발행 및 마지막 순번 저장
            wheel_velocity_publisher_->publish(msg);
            last_wheel_sequence_ = wheel.sequence;
        }
    );
}

// [IMU]
void robot_publisher::publish_corrected_imu(const sensor_msgs::msg::Imu &imu) const {
    corrected_imu_publisher_->publish(imu);
}
