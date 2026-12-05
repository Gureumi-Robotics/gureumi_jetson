//
// Created by jinsung on 11/29/26.
//

#ifndef GUREUMI_JETSON_WEBSOCKET_CLIENT_H
#define GUREUMI_JETSON_WEBSOCKET_CLIENT_H

#pragma once

#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/websocket.hpp>


#include <functional>
#include <nlohmann/json_fwd.hpp>

enum class ServerMessageType {
    Unknown,
    MotorCommand,
};

class websocket_client {
public:
    explicit websocket_client(boost::asio::io_context &context);

    void open(const std::string &host, const std::string &port, const std::string&robot_id);

    using MessageHandler =
    std::function<void(ServerMessageType type, const nlohmann::json &json)>;

    void read_server_data(MessageHandler on_message);

    void send_status();

private:
    boost::asio::io_context &context_;
    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_;
    boost::beast::flat_buffer receive_buffer_;
    ServerMessageType currentType_ = ServerMessageType::Unknown;
    bool status_sending_ = false;
};


#endif //GUREUMI_JETSON_WEBSOCKET_CLIENT_H
