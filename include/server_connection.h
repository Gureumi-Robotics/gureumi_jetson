//
// Created by jinsung on 11/29/26.
//

#ifndef DELIVERY_ROBOT_SERVER_CONNECTION_H
#define DELIVERY_ROBOT_SERVER_CONNECTION_H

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

class server_connection {
public:
    explicit server_connection(boost::asio::io_context &context);

    void open();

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


#endif //DELIVERY_ROBOT_SERVER_CONNECTION_H
