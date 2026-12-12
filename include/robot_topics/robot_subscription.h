//
// Created by jinsung on 12/5/26.
//

#ifndef GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H
#define GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <atomic>
#include "robot_publisher.h"
#include "../robot_state.h"

class robot_subscription {
public:
    explicit robot_subscription(
        rclcpp::Node &node,
        robot_state &robot_state
    );

private:
    rclcpp::TimerBase::SharedPtr lidar_timer_;
    bool lidar_received_ = false;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
};


#endif //GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H
