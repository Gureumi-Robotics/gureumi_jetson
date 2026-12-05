//
// Created by jinsung on 12/5/26.
//

#include "../../include/robot_topics/robot_subscription.h"

robot_subscription::robot_subscription(rclcpp::Node &node) {
    scan_subscription_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        rclcpp::SensorDataQoS(),
        [logger = node.get_logger()](const sensor_msgs::msg::LaserScan &scan) {
            RCLCPP_INFO_ONCE(logger, "/scan 첫 수신, 거리 항목 %zu개", scan.ranges.size());
        }
    );
}
