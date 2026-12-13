#include "../include/robot_node.h"

#include <chrono>


RobotNode::RobotNode(robot_state &robot_state)
    : rclcpp::Node("robot_node"),
      publisher_(*this, robot_state),
      subscription_(*this, robot_state) {
}
