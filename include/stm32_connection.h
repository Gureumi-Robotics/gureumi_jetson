//
// Created by jinsung on 11/29/26.
//

#pragma once

#ifndef GUREUMI_JETSON_STM32_CONNECTION_H
#define GUREUMI_JETSON_STM32_CONNECTION_H

#include <boost/asio/serial_port.hpp>
#include <boost/asio/streambuf.hpp>
#include <functional>
#include <string>

class stm32_connection {
public:
    explicit stm32_connection(boost::asio::io_context& context);
    void open();
    void send_command_to_stm32(const std::string& command);
    void receive_from_stm32(std::function<void(const std::string&)>);

private:
    boost::asio::serial_port uart_;
    boost::asio::streambuf uart_receive_buffer_;
};


#endif //GUREUMI_JETSON_STM32_CONNECTION_H
