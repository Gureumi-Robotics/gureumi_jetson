#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/core/buffers_to_string.hpp>
#include <boost/beast/core/flat_buffer.hpp>
#include <chrono>
#include <nlohmann/json.hpp>
#include <boost/asio/serial_port.hpp>
#include <boost/asio/write.hpp>
#include <boost/asio/read_until.hpp>
#include <boost/asio/streambuf.hpp>
#include <istream>

class RobotNode : public rclcpp::Node {
    boost::asio::io_context context_;
    boost::asio::serial_port uart_{context_};
    boost::asio::streambuf uart_receive_buffer_;
    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_{context_};

    boost::beast::flat_buffer receive_buffer_;
    bool sending_ = false;
    rclcpp::TimerBase::SharedPtr network_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    void read_uart() {
        boost::asio::async_read_until(
            uart_, uart_receive_buffer_, '\n',
            [this](boost::system::error_code ec, std::size_t) {
                if (ec) {
                    RCLCPP_WARN(
                        get_logger(), "UART receive failed: %s",
                        ec.message().c_str());
                    return;
                }
                std::istream input(&uart_receive_buffer_);
                std::string line;
                std::getline(input, line);
                RCLCPP_INFO(
                    get_logger(), "STM32 echo %s", line.c_str());
                read_uart();
            });
    }

    void read_server() {
        ws_.async_read(
            receive_buffer_,
            [this](boost::system::error_code ec, std::size_t) {
                if (ec) {
                    RCLCPP_WARN(
                        get_logger(), "server receive failed: %s",
                        ec.message().c_str());
                    return;
                }
                const auto message =
                        boost::beast::buffers_to_string(receive_buffer_.data());
                const auto data = nlohmann::json::parse(message, nullptr, false);

                if (data.is_object() &&
                    data.value("type", nlohmann::json{}) == "motor_command" &&
                    data.contains("command") &&
                    data["command"].is_string()) {
                    const auto command = data["command"].get<std::string>();
                    const std::string uartMessage =
                            "motor_command," + command + "\n";
                    boost::asio::write(uart_, boost::asio::buffer(uartMessage));
                    RCLCPP_INFO(
                        get_logger(), "motor command: %s", command.c_str());
                }
                receive_buffer_.consume(receive_buffer_.size());
                read_server();
            });
    }

    void connect_server() {
        boost::asio::ip::tcp::resolver resolver(context_);
        // auto addresses = resolver.resolve("43.201.10.151", "80");
        auto addresses = resolver.resolve("127.0.0.1", "8000");
        boost::asio::connect(ws_.next_layer(), addresses);
        // ws_.handshake("43.201.10.151:80", "/ws/robot");
        ws_.handshake("127.0.0.1:8000", "/ws/robot?robot_id=1");
        ws_.text(true);
    }

    void send_status() {
        // 이미 전송 중이면 이번 값은 버린다. 따로 쌓아두지 않는다.
        if (sending_) {
            return;
        }

        if (!ws_.is_open()) {
            RCLCPP_WARN(get_logger(), "server is not connected");
            return;
        }

        nlohmann::json status = {{"jetson_status", 1}};
        auto message = std::make_shared<std::string>(status.dump());
        sending_ = true;

        // 전송을 시작하고 바로 돌아온다.
        ws_.async_write(
            boost::asio::buffer(*message),
            [this, message](boost::system::error_code ec, std::size_t) {
                // 전송이 끝났으므로 다음 데이터를 보낼 수 있다.
                sending_ = false;

                if (ec) {
                    RCLCPP_WARN(
                        get_logger(), "server send failed: %s",
                        ec.message().c_str());
                }
            });
    }

public:
    RobotNode() : Node("robot_node") {
        uart_.open("/dev/ttyACM0");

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

        read_uart();
        connect_server();
        read_server();


        network_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() {
                context_.restart();
                context_.poll();
            });
        status_timer_ = create_wall_timer(
            std::chrono::seconds(1),
            [this]() {
                send_status();
            });
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotNode>());
    rclcpp::shutdown();
    return 0;
}
