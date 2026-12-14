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
    const auto addresses = resolver.resolve(host, port);
    boost::asio::connect(ws_.next_layer(), addresses);
    ws_.handshake(host + ":" + port, "/ws/robot?robot_id=" + robot_id);
    ws_.text(true);
    schedule_status_send();
    schedule_lidar_send();
    schedule_imu_send();
}

// [Receive]
void websocket_client::read_server_data(
    const MessageHandler &on_message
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
                    if ((mode == "manual" || mode == "auto") && status_.get_mode() != mode.get<std::string>()) {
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

void websocket_client::schedule_imu_send() {
    imu_timer_.expires_after(std::chrono::milliseconds(100));
    imu_timer_.async_wait([this](const boost::system::error_code &ec) {
        if (ec) {
            return;
        }
        if (ws_.is_open()) {
            enqueue_imu_message();
            // TODO: 추후 분리하기
            enqueue_lrm_message();
            write_message();
        }
        schedule_imu_send();
    });
}

// [Device]
void websocket_client::enqueue_device_message() {
    const DeviceDTO deviceDTO = status_.to_device_dto();
    const DriveDTO drive_dto = status_.to_drive_dto();

    device_status_message_ = nlohmann::json{
        {"type", "device"},
        {
            "data", {
                {"jetson_status", deviceDTO.jetson_status},
                {"stm32_status", deviceDTO.stm32_status},
                {"mode", drive_dto.drive_mode}, // 주행 모드 (manual, auto)
                {"lidar_connected", deviceDTO.lidar_connected},
                {"lidar_status", deviceDTO.lidar_status},
                {"lidar_error_code", deviceDTO.lidar_error_code},
                {"camera_connected", deviceDTO.camera_connected},
                {"camera_temperature_status", deviceDTO.camera_temperature_status}
            }
        }
    }.dump();

    queue_push_message(std::move(device_status_message_));
}

// [Drive]
void websocket_client::enqueue_drive_message() {
    const DriveDTO driveDTO = status_.to_drive_dto();
    drive_status_message_ = nlohmann::json{
        {"type", "drive"},
        {
            "data", {
                {"mode", driveDTO.drive_mode},
                {"left_encoder_count", driveDTO.left_encoder_count},
                {"right_encoder_count", driveDTO.right_encoder_count},
                {"stm32_timestamp_ms", driveDTO.stm32_timestamp_ms},
                {"left_speed_m_s", driveDTO.left_speed_m_s},
                {"right_speed_m_s", driveDTO.right_speed_m_s},
                {"total_distance_m", driveDTO.total_distance_m}
            }
        }
    }.dump();

    queue_push_message(std::move(drive_status_message_));
}

// [LiDAR]
void websocket_client::enqueue_lidar_message() {
    const LidarDTO lidarDTO = status_.to_lidar_dto();
    if (!lidarDTO.scan) {
        return;
    }

    const auto &scan = *lidarDTO.scan;
    lidar_status_message_ = nlohmann::json{
        {"type", "lidar_scan"},
        {
            "data", {
                {"device_id", lidarDTO.device_id},
                {"data_type", lidarDTO.data_type},
                {"lidar_connected", lidarDTO.lidar_connected},
                {"lidar_status", lidarDTO.lidar_status},
                {
                    "stamp", {
                        {"sec", scan.header.stamp.sec},
                        {"nanosec", scan.header.stamp.nanosec}
                    }
                },
                {"angle_min", scan.angle_min},
                {"angle_max", scan.angle_max},
                {"angle_increment", scan.angle_increment},
                {"time_increment", scan.time_increment},
                {"scan_time", scan.scan_time},
                {"range_min", scan.range_min},
                {"range_max", scan.range_max},
                {"ranges", scan.ranges},
                {"intensities", scan.intensities}
            }
        }
    }.dump();

    queue_push_message(std::move(lidar_status_message_));
}

// [LRM(camera)]
void websocket_client::enqueue_lrm_message() {
    const LrmDTO lrmDTO = status_.to_lrm_dto();
    lrm_status_message_ = nlohmann::json{
        {"type", "lrm"},
        {
            "data", {
                {"device_id", lrmDTO.device_id},
                {"data_type", lrmDTO.data_type},
                {"distance_mm", lrmDTO.lrm_distance_mm_}
            }
        }
    }.dump();
    queue_push_message(std::move(lrm_status_message_));
}

// [IMU]
void websocket_client::enqueue_imu_message() {
    const auto imu = status_.to_imu_dto();
    if (!imu) {
        return;
    }

    queue_push_message(nlohmann::json{
        {"type", "imu"},
        {
            "data", {
                {"device_id", imu->device_id},
                {"data_type", imu->data_type},
                {
                    "stamp", {
                        {"sec", imu->stamp.sec},
                        {"nanosec", imu->stamp.nanosec}
                    }
                },
                {
                    "angular_velocity", {
                        {"x", imu->angular_velocity.x},
                        {"y", imu->angular_velocity.y},
                        {"z", imu->angular_velocity.z}
                    }
                },
                {
                    "linear_acceleration", {
                        {"x", imu->linear_acceleration.x},
                        {"y", imu->linear_acceleration.y},
                        {"z", imu->linear_acceleration.z}
                    }
                }
            }
        }
    }.dump());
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
