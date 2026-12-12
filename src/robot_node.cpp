#include "../include/robot_node.h"

#include <chrono>


RobotNode::RobotNode(robot_state &robot_state)
    : rclcpp::Node("robot_node"),
      publisher_(*this, robot_state),
      subscription_(*this, robot_state) {
}

void RobotNode::publish_wheel_velocity(double left_speed_m_s, double right_speed_m_s) const {
    publisher_.publish_wheel_velocity(left_speed_m_s, right_speed_m_s);
}
