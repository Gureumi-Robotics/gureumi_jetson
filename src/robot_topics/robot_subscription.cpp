//
// Created by jinsung on 12/5/26.
//

#include "../../include/robot_topics/robot_subscription.h"

robot_subscription::robot_subscription(
    rclcpp::Node &node,
    const robot_publisher &publisher,
    const std::atomic<bool> &is_moving
) {
    scan_subscription_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        rclcpp::SensorDataQoS(),
        [logger = node.get_logger()](const sensor_msgs::msg::LaserScan &scan) {
            RCLCPP_INFO_ONCE(logger, "/scan 첫 수신, 거리 항목 %zu개", scan.ranges.size());
        }
    );
    // 카메라 IMU 메시지 들어올때 마다 Y축 회전 속도 보정
    imu_subscription_ = node.create_subscription<sensor_msgs::msg::Imu>(
        "/camera/gyro_accel/sample",
        rclcpp::SensorDataQoS(),
        [&publisher, &is_moving](const sensor_msgs::msg::Imu &imu) {
            publisher.publish_corrected_imu(imu, is_moving.load());
        }
    );
}
