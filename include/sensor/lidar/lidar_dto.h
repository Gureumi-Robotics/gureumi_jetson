#ifndef GUREUMI_JETSON_LIDAR_DTO_H
#define GUREUMI_JETSON_LIDAR_DTO_H

#include <string>
#include <vector>
#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/detail/laser_scan__struct.hpp>

// [LiDAR] C1 측정 데이터
struct LidarDTO {
    std::string data_type;
    std::string device_id;
    bool lidar_connected;
    int lidar_status;

    // ROS 2 원본 측정 메시지를 읽기 전용으로 공유
    // header.stamp: 측정 시각
    // angle_min, angle_max, angle_increment: 시작 각도, 종료 각도, 각도 간격 (rad)
    // time_increment, scan_time: 측정점 시간 간격, 한 바퀴 측정 시간 (s)
    // range_min, range_max: 최소 및 최대 유효 거리 (m)
    // ranges: 방향별 거리 배열 (m)
    // intensities: 신호 강도 배열
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
};

#endif // GUREUMI_JETSON_LIDAR_DTO_H
