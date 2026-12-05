//
// Created by jinsung on 11/29/26.
//

#pragma once

#include <rclcpp/rclcpp.hpp>

class websocket_client;

class RobotNode : public rclcpp::Node {
public:
    explicit RobotNode(websocket_client &server);

private:
    websocket_client &server_;
    rclcpp::TimerBase::SharedPtr status_timer_;
};
