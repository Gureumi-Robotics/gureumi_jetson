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
#include "../shared_status.h"


enum class ServerMessageType {
    Unknown,
    MotorCommand,
    ModeCommand,
};

class websocket_client {
public:
    explicit websocket_client(boost::asio::io_context &context, shared_status &status);

    void open(const std::string &host, const std::string &port, const std::string &robot_id);

    using MessageHandler = std::function<void(ServerMessageType type, const nlohmann::json &json)>;

    void read_server_data(MessageHandler on_message);

private:
    void schedule_status_send();

    void send_status();

    boost::asio::io_context &context_;
    shared_status &status_;
    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_;

    boost::asio::steady_timer status_timer_{context_};
    boost::beast::flat_buffer receive_buffer_;
    ServerMessageType currentType_ = ServerMessageType::Unknown;
    bool status_sending_ = false;
    std::string status_message_;
};


#endif //GUREUMI_JETSON_WEBSOCKET_CLIENT_H
