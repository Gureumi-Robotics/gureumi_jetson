//
// Created by jinsung on 12/13/26.
//

#ifndef GUREUMI_JETSON_IMU_PROCESSOR_H
#define GUREUMI_JETSON_IMU_PROCESSOR_H
#include <sensor_msgs/msg/detail/imu__builder.hpp>


class imu_processor {
public:
    // [IMU]
    static sensor_msgs::msg::Imu correct_gyro_y(
        const sensor_msgs::msg::Imu &imu,
        bool is_moving
    );
};


#endif //GUREUMI_JETSON_IMU_PROCESSOR_H
