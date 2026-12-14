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
    // [WebSocket]
    explicit websocket_client(boost::asio::io_context &context, robot_state &status);

    void open(const std::string &host, const std::string &port, const std::string &robot_id);

    // [Receive]
    using MessageHandler = std::function<void(ServerMessageType type, const nlohmann::json &json)>;

    void read_server_data(const MessageHandler &on_message);

private:
    // [Timer]
    // 주기 관리
    void schedule_status_send();

    void schedule_lidar_send();

    void schedule_imu_send();

    // [Device]
    // 디바이스 상태 정보
    void enqueue_device_message();

    // [Drive]
    // 주행 데이터
    void enqueue_drive_message();

    // [LiDAR]
    void enqueue_lidar_message();

    // [LRM(camera)]
    void enqueue_lrm_message();

    // [IMU]
    void enqueue_imu_message();

    // [Send]
    void queue_push_message(std::string message);

    void write_message();

    // [WebSocket]
    boost::asio::io_context &context_;
    robot_state &status_;
    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_;

    // [Device] - Timer
    boost::asio::steady_timer status_timer_{context_};

    // [LiDAR] - Timer
    boost::asio::steady_timer lidar_timer_{context_};
    // [IMU] - Timer
    boost::asio::steady_timer imu_timer_{context_};

    // [Receive]
    boost::beast::flat_buffer receive_buffer_;
    ServerMessageType currentType_ = ServerMessageType::Unknown;

    // [Send]
    bool status_sending_ = false;
    std::string device_status_message_;
    std::string drive_status_message_;
    std::string lidar_status_message_;
    std::string lrm_status_message_;

    // [Send] - Queue
    std::queue<std::string> send_queue_;
};


#endif //GUREUMI_JETSON_WEBSOCKET_CLIENT_H
