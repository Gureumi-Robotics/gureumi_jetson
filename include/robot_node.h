//
// Created by jinsung on 11/29/26.
//

#pragma once

#include <rclcpp/rclcpp.hpp>

class server_connection;

class RobotNode : public rclcpp::Node {
public:
    explicit RobotNode(server_connection &server);

private:
    server_connection &server_;
    rclcpp::TimerBase::SharedPtr status_timer_;
};
