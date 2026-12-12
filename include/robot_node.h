//
// Created by jinsung on 11/29/26.
//

#pragma once

#include <rclcpp/rclcpp.hpp>
#include "robot_topics/robot_publisher.h"
#include "robot_topics/robot_subscription.h"
#include "robot_state.h"

class RobotNode : public rclcpp::Node {
public:
    explicit RobotNode(robot_state &robot_state);

    void publish_wheel_velocity(double left_speed_m_s,
                                double right_speed_m_s) const;

private:
    robot_publisher publisher_;
    robot_subscription subscription_;
};
