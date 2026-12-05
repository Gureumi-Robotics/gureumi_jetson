//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ENCODER_MATH_H
#define GUREUMI_JETSON_ENCODER_MATH_H
#include <cstdint>
#include <string>
#include "../http/http_client.h"

struct EncoderSample {
    std::uint16_t left_encoder;
    std::uint16_t right_encoder;
    std::uint32_t ms;
};

EncoderSample calculate_wheel_motion(const std::string &line, const RobotSettings &settings);


#endif //GUREUMI_JETSON_ENCODER_MATH_H
