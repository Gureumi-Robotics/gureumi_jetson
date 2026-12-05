//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_HTTP_CLIENT_H
#define GUREUMI_JETSON_HTTP_CLIENT_H

#include <string>

struct RobotSettings {
    double wheel_radius_cm;
    double left_encoder_per_revolution;
    double right_encoder_per_revolution;
};

class http_client {
public:
    http_client(const std::string &host, const std::string &port, const std::string &robot_id);

    RobotSettings get_settings();

private:
    std::string host_;
    std::string port_;
    std::string robot_id_;
};


#endif //GUREUMI_JETSON_HTTP_CLIENT_H
