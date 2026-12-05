//
// Created by jinsung on 12/5/26.
//

#ifndef GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H
#define GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class robot_subscription {
public:
    explicit robot_subscription(rclcpp::Node &node);

private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
};


#endif //GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H
