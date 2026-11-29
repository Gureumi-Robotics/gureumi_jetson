#include "../include/robot_node.h"
#include "../include/server_connection.h"

#include <chrono>

RobotNode::RobotNode(server_connection& server)
    : rclcpp::Node("robot_node"), server_(server) {
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
        server_.send_status();
    });
}
