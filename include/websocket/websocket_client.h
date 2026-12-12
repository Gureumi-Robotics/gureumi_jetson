//
// Created by jinsung on 11/29/26.
//

#ifndef GUREUMI_JETSON_WEBSOCKET_CLIENT_H
#define GUREUMI_JETSON_WEBSOCKET_CLIENT_H

#pragma once

#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/asio/steady_timer.hpp>

#include <functional>
#include <nlohmann/json_fwd.hpp>

#include "../robot_node.h"
#include "../robot_state.h"


enum class ServerMessageType {
    Unknown,
    MotorCommand,
    ModeCommand,
};

class websocket_client {
public:
    explicit websocket_client(boost::asio::io_context &context, robot_state &status);

    void open(const std::string &host, const std::string &port, const std::string &robot_id);

    using MessageHandler = std::function<void(ServerMessageType type, const nlohmann::json &json)>;

    void read_server_data(MessageHandler on_message);

private:
    // 주기 관리
    void schedule_status_send();
    void schedule_lidar_send();

    // 디바이스 상태 정보
    void enqueue_device_message();

    // 주행 데이터
    void enqueue_drive_message();
    boost::asio::io_context &context_;
    robot_state &status_;
    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_;

    boost::asio::steady_timer status_timer_{context_};
    boost::asio::steady_timer lidar_timer_{context_};
    boost::beast::flat_buffer receive_buffer_;
    ServerMessageType currentType_ = ServerMessageType::Unknown;
    bool status_sending_ = false;
    std::string device_status_message_;
    std::string drive_status_message_;

    std::queue<std::string> send_queue_;

    void write_message();

    void queue_push_message(std::string message);

    void enqueue_lidar_message();
};


#endif //GUREUMI_JETSON_WEBSOCKET_CLIENT_H
