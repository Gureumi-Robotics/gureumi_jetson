//
// Created by jinsung on 12/6/26.
//

#include "../../include/http/http_client.h"

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core/flat_buffer.hpp>
#include <boost/beast/http/empty_body.hpp>
#include <boost/beast/http/message.hpp>
#include <boost/beast/http/read.hpp>
#include <boost/beast/http/string_body.hpp>
#include <boost/beast/http/write.hpp>

#include "nlohmann/json.hpp"
#include "nlohmann/json_fwd.hpp"

namespace http = boost::beast::http;
using tcp = boost::asio::ip::tcp;

http_client::http_client(const std::string &host, const std::string &port, const std::string &robot_id) {
    host_ = host;
    port_ = port;
    robot_id_ = robot_id;
}

RobotSettings http_client::get_settings() {
    boost::asio::io_context context;
    tcp::resolver resolver(context);
    tcp::socket socket(context);
    boost::asio::connect(socket, resolver.resolve(host_, port_));

    http::request<http::empty_body> req{http::verb::get, "/robots/" + robot_id_ + "/settings", 11};
    req.set(http::field::host, host_ + ":" + port_);
    http::write(socket, req);


    boost::beast::flat_buffer buffer;
    http::response<http::string_body> res;
    http::read(socket, buffer, res);

    if (res.result() != http::status::ok) {
    }
    // 응답 본문 JSON,
    const auto json = nlohmann::json::parse(res.body());
    RobotSettings settings{};
    settings.wheel_radius_cm = json.at("wheel_radius_cm").get<double>();
    settings.left_encoder_per_revolution = json.at("left_encoder_per_revolution").get<double>();
    settings.right_encoder_per_revolution = json.at("right_encoder_per_revolution").get<double>();
    return settings;
}
