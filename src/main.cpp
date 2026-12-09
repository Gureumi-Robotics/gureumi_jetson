//
// Created by jinsung on 11/29/26.
//

#include <fstream>

#include "../include/stm32_connection.h"
#include "../include/websocket/websocket_client.h"
#include "../include/robot_topics/robot_subscription.h"
#include "../include/http/http_client.h"

#include <boost/asio/io_context.hpp>
#include <nlohmann/json_fwd.hpp>
#include "../include/robot_node.h"
#include <memory>
#include <thread>

#include "../include/utils/encoder_math.h"
#include "nlohmann/json.hpp"
#include "../include/shared_status.h"
#include "../include/robot_topics/robot_publisher.h"

void handle_server_message(
    ServerMessageType type,
    const nlohmann::json &data,
    stm32_connection &stm32
) {
    if (type == ServerMessageType::MotorCommand) {
        if (data.contains("command") && data["command"].is_string()) {
            const auto command = data["command"].get<std::string>();
            stm32.send_command_to_stm32("motor_command," + command);
        }
    } else if (type == ServerMessageType::ModeCommand) {
        if (data.contains("mode") && data["mode"].is_string()) {
            const auto mode = data["mode"].get<std::string>();
            stm32.send_command_to_stm32("mode_command," + mode);
        }
    }
}

int load_server_config(std::string &host, std::string &port, std::string &robot_id) {
    try {
        // std::ifstream file("config/server.json");
        std::ifstream file("config/test_server.json");
        const auto config = nlohmann::json::parse(file);
        host = config.at("host").get<std::string>();
        port = config.at("port").get<std::string>();
        robot_id = config.at("robot_id").get<std::string>();
    } catch (const nlohmann::json::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("robot_node"),
                     "config/server.json 읽기 실패: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    return 0;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    // 서버 주소 담을 변수
    std::string host;
    std::string port;
    std::string robot_id;

    if (load_server_config(host, port, robot_id) != 0) {
        return 1;
    }

    http_client client(host, port, robot_id);
    client.fetch_robot_settings();

    boost::asio::io_context context;
    shared_status state{};
    encoder_math encoder_math{};
    stm32_connection stm32(context);
    websocket_client server(context, state);

    stm32.open();
    server.open(host, port, robot_id);
    auto node = std::make_shared<RobotNode>();
    // pub 발행
    robot_publisher publisher{*node};
    // sub 구독
    robot_subscription subscription{*node, publisher, state.is_moving_};

    // stm32 수신
    stm32.receive_from_stm32(
        [node, &client, &state, &encoder_math, &publisher](const std::string &line) {
            // RCLCPP_INFO(node->get_logger(),
            //             "STM32 echo %s | 서버 설정 반지름=%.2fcm, 한 바퀴당 카운트 왼쪽=%.2f 오른쪽=%.2f",
            //             line.c_str(), settings.wheel_radius_cm,
            //             settings.left_encoder_per_revolution, settings.right_encoder_per_revolution);

            if (line == "stm32_heartbeat") {
                state.record_stm32_heartbeat();
                return;
            }
            try {
                encoder_math.calculate_wheel_motion(line, client, state);
                const SharedStatus dto = state.to_dto();
                publisher.publish_wheel_velocity(
                    dto.left_speed_m_s,
                    dto.right_speed_m_s
                );
            } catch (const std::exception &e) {
                RCLCPP_WARN(node->get_logger(), "엔코더 한 줄 건너뜀: %s", e.what());
            }
        }
    );

    server.read_server_data(
        [&stm32](ServerMessageType type, const nlohmann::json &data) {
            handle_server_message(type, data, stm32);
        }
    );

    std::thread network_thread([&context]() {
        context.run();
    });
    rclcpp::spin(node);

    context.stop();
    network_thread.join();
    rclcpp::shutdown();

    return 0;
}
