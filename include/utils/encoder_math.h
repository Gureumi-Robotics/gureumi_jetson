//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ENCODER_MATH_H
#define GUREUMI_JETSON_ENCODER_MATH_H
#include <string>
#include "../http/http_client.h"
#include "../robot_state.h"

struct EncoderSample {
    std::uint16_t left_encoder;
    std::uint16_t right_encoder;
    std::uint32_t ms;
};

class encoder_math {
public:
    // [Encoder]
    void parse_encoder_line(const std::string &line);

    // [Drive]
    EncoderSample calculate_wheel_motion(
        const std::string &line,
        http_client &settings,
        robot_state &status
    );

    static double calculate_linear_speed(
        double left_speed, double right_speed
    );

private:
    // [Encoder] - Sample
    std::uint16_t left_encoder_ = 0;
    std::uint16_t right_encoder_ = 0;
    std::uint32_t ms_ = 0;
    // 데이터 받았는지 확인
    bool has_previous_sample_ = false;
};

#endif //GUREUMI_JETSON_ENCODER_MATH_H
