//
// Created by jinsung on 12/5/26.
//

#include "../../include/robot_topics/robot_subscription.h"

robot_subscription::robot_subscription(
    rclcpp::Node &node,
    robot_state &robot_state
) {
    scan_subscription_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        rclcpp::SensorDataQoS(),
        [this, &robot_state, logger = node.get_logger()](const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan) {
            lidar_received_ = true;
            RCLCPP_INFO_ONCE(logger, "/scan 첫 수신, 거리 항목 %zu개", scan->ranges.size());
            robot_state.update_lidar_scan(std::move(scan));
        }
    );
    lidar_health_subscription_ = node.create_subscription<sllidar_ros2::msg::LidarHealth>(
        "/lidar/health",
        rclcpp::QoS(1).transient_local(),
        [&robot_state](const sllidar_ros2::msg::LidarHealth &lidar_health) {
            robot_state.update_lidar_health(lidar_health);
        }
    );

    camera_status_subscription_ = node.create_subscription<orbbec_camera_msgs::msg::DeviceStatus>(
        "/camera/device_status",
        rclcpp::SensorDataQoS(),
        [&robot_state](const orbbec_camera_msgs::msg::DeviceStatus &camera_device_status) {
            robot_state.update_camera_state(camera_device_status.device_online);
        }
    );
    diagnostic_status_subscription_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics",
        rclcpp::SensorDataQoS(),
        [&robot_state](const diagnostic_msgs::msg::DiagnosticArray &diagnostic_status) {
            for (const auto &status: diagnostic_status.status) {
                if (status.name == "camera: Temperatures") {
                    robot_state.update_diagnostic_status(status.level);
                    break;
                }
            }
        }
    );

    lrm_distance_subscription_ = node.create_subscription<std_msgs::msg::Int32>(
        "/camera/lrm/obstacle_distance",
        rclcpp::SensorDataQoS(),
        [&robot_state](const std_msgs::msg::Int32 &lrm_distance) {
            robot_state.update_lrm_distance(lrm_distance.data);
        }
    );


    lidar_timer_ = node.create_wall_timer(
        std::chrono::seconds(1),
        [this, &robot_state, logger = node.get_logger()]() {
            // 연결끊김 2초 소요 가능성 있음,
            RCLCPP_INFO(logger, "lidar_received: %s", lidar_received_ ? "true" : "false");
            robot_state.update_lidar_state(lidar_received_);
            lidar_received_ = false;
        }
    );
    // 카메라 IMU 메시지 들어올때 마다 Y축 회전 속도 보정
    imu_subscription_ = node.create_subscription<sensor_msgs::msg::Imu>(
        "/camera/gyro_accel/sample",
        rclcpp::SensorDataQoS(),
        [&robot_state](const sensor_msgs::msg::Imu &imu) {
            robot_state.update_imu_data(imu);
        }
    );
}
