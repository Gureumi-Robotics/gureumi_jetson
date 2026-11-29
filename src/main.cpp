//
// Created by jinsung on 11/29/26.
//

#include "../include/stm32_connection.h"
#include "../include/server_connection.h"

#include <boost/asio/io_context.hpp>
#include <nlohmann/json_fwd.hpp>
#include "../include/robot_node.h"
#include <memory>
#include <thread>

#include "nlohmann/json.hpp"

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
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    boost::asio::io_context context;
    stm32_connection stm32(context);
    server_connection server(context);

    stm32.open();
    server.open();
    auto node = std::make_shared<RobotNode>(server);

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
