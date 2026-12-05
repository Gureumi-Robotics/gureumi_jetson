#include "../include/robot_node.h"
#include "../include/websocket/websocket_client.h"

#include <chrono>

RobotNode::RobotNode(websocket_client& server)
    : rclcpp::Node("robot_node"), server_(server) {
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
        server_.send_status();
    });
}
