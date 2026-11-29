//
// Created by jinsung on 11/29/26.
//

#include "../include/server_connection.h"

#include <boost/asio/connect.hpp>
#include <boost/beast/core/buffers_to_string.hpp>
#include <rclcpp/logging.hpp>
#include "nlohmann/json_fwd.hpp"
#include <rclcpp/logger.hpp>
#include <nlohmann/json.hpp>

server_connection::server_connection(boost::asio::io_context &context)
    : context_(context), ws_(context) {
}

void server_connection::open() {
    boost::asio::ip::tcp::resolver resolver(context_);
    // auto addresses = resolver.resolve("43.201.10.151", "80");
    auto addresses = resolver.resolve("127.0.0.1", "8000");
    boost::asio::connect(ws_.next_layer(), addresses);
    // ws_.handshake("43.201.10.151:80", "/ws/robot");
    ws_.handshake("127.0.0.1:8000", "/ws/robot?robot_id=1");
    ws_.text(true);
}

void server_connection::read_server_data(
    MessageHandler on_message
) {
    ws_.async_read(
        receive_buffer_,
        [this, on_message](boost::system::error_code ec, std::size_t) {
            if (ec) {
                RCLCPP_WARN(
                    rclcpp::get_logger("server_connection"),
                    "server receive failed: %s",
                    ec.message().c_str()
                );
                return;
            }
            const auto message =
                    boost::beast::buffers_to_string(receive_buffer_.data());
            const auto data = nlohmann::json::parse(message, nullptr, false);
            currentType_ = ServerMessageType::Unknown;
            if (data.is_object()) {
                const auto receivedType = data.value("type", nlohmann::json{});
                if (receivedType == "motor_command") {
                    currentType_ = ServerMessageType::MotorCommand;
                }
            }
            on_message(currentType_, data);
            receive_buffer_.consume(receive_buffer_.size());
            read_server_data(on_message);
        });
}

void server_connection::send_status() {
    boost::asio::post(context_, [this]() {
        if (status_sending_) {
            return;
        }

        if (!ws_.is_open()) {
            RCLCPP_WARN(rclcpp::get_logger("server_connection"),
                        "server is not connected");
            return;
        }

        static const std::string message = R"({"jetson_status":1})";
        status_sending_ = true;

        ws_.async_write(
            boost::asio::buffer(message),
            [this](boost::system::error_code ec, std::size_t) {
                status_sending_ = false;
                if (ec) {
                    RCLCPP_WARN(rclcpp::get_logger("server_connection"),
                                "server send failed: %s", ec.message().c_str());
                }
            });
    });
}
