//
// Created by jinsung on 11/29/26.
//
#include <boost/asio/read_until.hpp>
#include <istream>
#include "../include/stm32_connection.h"
#include <boost/asio/write.hpp>
#include <rclcpp/logging.hpp>

// [STM32]
stm32_connection::stm32_connection(boost::asio::io_context &context) : uart_(context) {
}


void stm32_connection::open() {
    uart_.open(
        "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066FFF495386665067042409-if02"
    );
    uart_.set_option(
        boost::asio::serial_port_base::baud_rate(115200));
    uart_.set_option(
        boost::asio::serial_port_base::character_size(8));
    uart_.set_option(
        boost::asio::serial_port_base::parity(
            boost::asio::serial_port_base::parity::none));
    uart_.set_option(
        boost::asio::serial_port_base::stop_bits(
            boost::asio::serial_port_base::stop_bits::one));
    uart_.set_option(
        boost::asio::serial_port_base::flow_control(
            boost::asio::serial_port_base::flow_control::none));
}

// [Send]
void stm32_connection::send_command_to_stm32(const std::string &command) {
    const std::string line = command + "\n";
    try {
        boost::asio::write(uart_, boost::asio::buffer(line));
    } catch (const boost::system::system_error &e) {
        RCLCPP_WARN(
            rclcpp::get_logger("stm32_connection"),
            "STM32 명령 송신 실패: %s",
            e.what()
        );
    }
}

// [Receive]
void stm32_connection::receive_from_stm32(std::function<void(const std::string &)> on_receive) {
    boost::asio::async_read_until(
        uart_, uart_receive_buffer_, "\n",
        [this, on_receive](boost::system::error_code ec, std::size_t) {
            if (ec) {
                return;
            }
            std::istream input(&uart_receive_buffer_);
            std::string line;
            std::getline(input, line);

            on_receive(line);
            receive_from_stm32(on_receive);
        });
}
