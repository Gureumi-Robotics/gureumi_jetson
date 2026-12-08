//
// Created by jinsung on 11/29/26.
//

#include "../../include/websocket/websocket_client.h"

#include <boost/asio/connect.hpp>
#include <boost/beast/core/buffers_to_string.hpp>
#include <rclcpp/logging.hpp>
#include "nlohmann/json_fwd.hpp"
#include <rclcpp/logger.hpp>
#include <nlohmann/json.hpp>
#include <chrono>

#include "../../include/shared_status.h"

websocket_client::websocket_client(boost::asio::io_context &context, shared_status &status)
    : context_(context), status_(status), ws_(context) {
}

void websocket_client::open(
    const std::string &host, const std::string &port, const std::string &robot_id
) {
    boost::asio::ip::tcp::resolver resolver(context_);
    auto addresses = resolver.resolve(host, port);
    boost::asio::connect(ws_.next_layer(), addresses);
    ws_.handshake(host + ":" + port, "/ws/robot?robot_id=" + robot_id);
    ws_.text(true);
    schedule_status_send();
}

void websocket_client::schedule_status_send() {
    status_timer_.expires_after(std::chrono::seconds(1));
    status_timer_.async_wait([this](const boost::system::error_code &ec) {
        if (ec) {
            return;
        }
        // stm32 하트비트 5초이상 끊겼는지
        status_.check_stm32_timeout();
        if (ws_.is_open()) {
            send_status();
        }
        schedule_status_send();
    });
}

void websocket_client::read_server_data(
    MessageHandler on_message
) {
    ws_.async_read(
        receive_buffer_,
        [this, on_message](boost::system::error_code ec, std::size_t) {
            if (ec) {
                RCLCPP_WARN(
                    rclcpp::get_logger("websocket_client"),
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

                    RCLCPP_INFO(rclcpp::get_logger("websocket_client"), "서버 수신 %s", message.c_str());
                }
                if (receivedType == "mode_command") {
                    const auto mode = data.value("mode", nlohmann::json{});
                    if ((mode == "manual" || mode == "auto") && status_.get_mode() != mode) {
                        status_.set_mode(mode);
                        currentType_ = ServerMessageType::ModeCommand;
                    }
                    RCLCPP_INFO(rclcpp::get_logger("websocket_client"), "서버 수신 %s", message.c_str());
                }
            }
            on_message(currentType_, data);
            receive_buffer_.consume(receive_buffer_.size());
            read_server_data(on_message);
        });
}

void websocket_client::send_status() {
    boost::asio::post(context_, [this]() {
        if (status_sending_) {
            return;
        }

        if (!ws_.is_open()) {
            RCLCPP_WARN(rclcpp::get_logger("websocket_client"),
                        "server is not connected");
            return;
        }
        const SharedStatus sharedDTO = status_.to_dto();
        status_message_ = nlohmann::json{
            {"jetson_status", sharedDTO.jetson_status},
            {"stm32_status", sharedDTO.stm32_status},
            {"mode", sharedDTO.mode},
            {"total_distance_m", sharedDTO.total_distance_m},
            {"left_speed_m_s", sharedDTO.left_speed_m_s},
            {"right_speed_m_s", sharedDTO.right_speed_m_s}
        }.dump();

        status_sending_ = true;

        ws_.async_write(
            boost::asio::buffer(status_message_),
            [this](boost::system::error_code ec, std::size_t) {
                status_sending_ = false;
                if (ec) {
                    RCLCPP_WARN(rclcpp::get_logger("websocket_client"),
                                "server send failed: %s", ec.message().c_str());
                }
            });
    });
}
