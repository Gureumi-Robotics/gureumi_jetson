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

#include "../../include/robot_state.h"

// [WebSocket]
websocket_client::websocket_client(boost::asio::io_context &context, robot_state &status)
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
    schedule_lidar_send();
}

// [Receive]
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

// [Timer]
void websocket_client::schedule_status_send() {
    status_timer_.expires_after(std::chrono::seconds(1));
    status_timer_.async_wait([this](const boost::system::error_code &ec) {
        if (ec) {
            return;
        }
        // stm32 하트비트 5초이상 끊겼는지
        status_.check_stm32_timeout();
        if (ws_.is_open()) {
            enqueue_device_message();
            enqueue_drive_message();
            write_message();
        }
        schedule_status_send();
    });
}

void websocket_client::schedule_lidar_send() {
    lidar_timer_.expires_after(std::chrono::milliseconds(100));
    lidar_timer_.async_wait([this](const boost::system::error_code &ec) {
        if (ec) {
            return;
        }
        if (ws_.is_open()) {
            enqueue_lidar_message();
            write_message();
        }
        schedule_lidar_send();
    });
}

// [Device]
void websocket_client::enqueue_device_message() {
    const DeviceDTO deviceDTO = status_.to_device_dto();
    const DriveDTO drive_dto = status_.to_drive_dto();

    device_status_message_ = nlohmann::json{
        {"jetson_status", deviceDTO.jetson_status},
        {"stm32_status", deviceDTO.stm32_status},
        {"mode", drive_dto.drive_mode}, // 주행 모드 (manual, auto)
        {"lidar_connected", deviceDTO.lidar_connected},
        {"lidar_status", deviceDTO.lidar_status},
        {"lidar_error_code", deviceDTO.lidar_error_code},
        {"camera_connected", deviceDTO.camera_connected},
        {"camera_temperature_status", deviceDTO.camera_temperature_status},
    }.dump();

    queue_push_message(std::move(device_status_message_));
}

// [Drive]
void websocket_client::enqueue_drive_message() {
    const DriveDTO driveDTO = status_.to_drive_dto();
    drive_status_message_ = nlohmann::json{
        {"mode", driveDTO.drive_mode},
        {"left_encoder_count", driveDTO.left_encoder_count},
        {"right_encoder_count", driveDTO.right_encoder_count},
        {"stm32_timestamp_ms", driveDTO.stm32_timestamp_ms},
        {"left_speed_m_s", driveDTO.left_speed_m_s},
        {"right_speed_m_s", driveDTO.right_speed_m_s},
        {"total_distance_m", driveDTO.total_distance_m},
    }.dump();

    queue_push_message(std::move(drive_status_message_));
}

// [LiDAR]
void websocket_client::enqueue_lidar_message() {
}

// [Send]
void websocket_client::queue_push_message(std::string message) {
    send_queue_.push(std::move(message));
}

void websocket_client::write_message() {
    // 전송 중 or 큐가 비어있으면 종료
    if (status_sending_ || send_queue_.empty()) {
        return;
    }
    // 서버 연결 확인
    if (!ws_.is_open()) {
        return;
    }
    // 전송 시작
    status_sending_ = true;

    ws_.async_write(
        boost::asio::buffer(send_queue_.front()),
        [this](boost::system::error_code ec, std::size_t) {
            status_sending_ = false;
            // 전송 실패
            if (ec) {
                RCLCPP_WARN(rclcpp::get_logger("websocket_client"),
                            "server send failed: %s", ec.message().c_str());
                return;
            }
            // 전송 완료된 메시지 제거
            send_queue_.pop();
            // 다음 메시지 전송
            write_message();
        });
}
