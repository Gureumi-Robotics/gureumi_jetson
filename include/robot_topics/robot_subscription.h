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
#include <std_msgs/msg/int32.hpp>
#include <orbbec_camera_msgs/msg/device_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
class robot_subscription {
public:
    explicit robot_subscription(
        rclcpp::Node &node,
        robot_state &robot_state
    );

private:
    // [LiDAR]
    // [LiDAR] - Timer
    rclcpp::TimerBase::SharedPtr lidar_timer_;
    bool lidar_received_ = false;

    // [LiDAR] - /scan
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    // [Lidar] - /lidar/health
    rclcpp::Subscription<sllidar_ros2::msg::LidarHealth>::SharedPtr lidar_health_subscription_;
    // [IMU]
    // [IMU] - imu_sub
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    // [DEPTH-CAMERA]
    // [camera] - /camera/device_status - sub - 상태용
    rclcpp::Subscription<orbbec_camera_msgs::msg::DeviceStatus>::SharedPtr camera_status_subscription_;
    // [camera] - /diagnostics - sub - 온도용
    rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_status_subscription_;
    // [camera] - /camera/lrm/obstacle_distance - LRM
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr lrm_distance_subscription_;
};


#endif //GUREUMI_JETSON_ROBOT_SUBSCRIPTION_H
