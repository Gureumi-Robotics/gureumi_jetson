//
// Created by jinsung on 12/6/26.
//

#include "../../include/utils/encoder_math.h"
#include <boost/algorithm/string.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/math/constants/constants.hpp>
#include <rclcpp/logging.hpp>


#include "../../include/robot_state.h"
#include "../../include/http/http_client.h"

// [Encoder]
// line = "encoder,left,123,right,456,ms,5000"
void encoder_math::parse_encoder_line(const std::string &line) {
    std::vector<std::string> parts;
    boost::split(parts, line, boost::is_any_of(","));

    // 세 값 모두 숫자로 변환되는지 먼저 확인
    const auto parsed_left = boost::lexical_cast<std::uint16_t>(parts.at(2));
    const auto parsed_right = boost::lexical_cast<std::uint16_t>(parts.at(4));
    const auto parsed_ms = boost::lexical_cast<std::uint32_t>(parts.at(6));

    // 모두 성공하면 클래스에 저장
    left_encoder_ = parsed_left;
    right_encoder_ = parsed_right;
    ms_ = parsed_ms;
}

static std::int32_t encoder_delta(std::uint16_t current, std::uint16_t previous) {
    const std::int32_t delta = current - previous;
    if (delta < -32768) {
        return delta + 65536;
    }
    if (delta > 32767) {
        return delta - 65536;
    }
    return delta;
}


// [Drive]
void encoder_math::calculate_wheel_motion(
    const std::string &line,
    const http_client &settings,
    robot_state &robot_status
) {
    RobotSettings robot_settings = settings.getRobotSettings();
    // 서버 반지름 8.25cm를 0.0825m로 변환
    const double wheel_radius_m = robot_settings.wheel_radius_cm / 100.0;
    // 지름 예시: 0.165m
    const double wheel_diameter_m = wheel_radius_m * 2.0;
    // 둘레 예시: 약 0.5184m
    const double wheel_circumference_m = wheel_diameter_m * boost::math::constants::pi<double>();

    const auto previous_left = left_encoder_;
    const auto previous_right = right_encoder_;
    const auto previous_ms = ms_;

    // 새 측정값 저장
    parse_encoder_line(line);

    robot_status.update_encoder_data(left_encoder_, right_encoder_, ms_);


    if (!has_previous_sample_) {
        has_previous_sample_ = true;
        return;
    }

    const auto left_delta = encoder_delta(left_encoder_, previous_left);
    const auto right_delta = encoder_delta(right_encoder_, previous_right);
    // 각 바퀴 몇 바퀴 돌았는지 구하고 둘레 곱
    const double left_distance_m =
            (left_delta / robot_settings.left_encoder_per_revolution) * wheel_circumference_m;
    const double right_distance_m =
            (right_delta / robot_settings.right_encoder_per_revolution) * wheel_circumference_m;

    // 누적 주행거리
    const double center_distance_m = (left_distance_m + right_distance_m) / 2.0;
    // 전체 거리 저장
    robot_status.add_distance_m(std::abs(center_distance_m));
    const double elapsed_s = (ms_ - previous_ms) / 1000.0;

    if (elapsed_s > 0.0) {
        // 속도 저장
        robot_status.set_wheel_speeds(
            left_distance_m / elapsed_s,
            right_distance_m / elapsed_s
        );
    }
};

double encoder_math::calculate_linear_speed(
    double left_speed,
    double right_speed
) {
    return (left_speed + right_speed) / 2.0;
}
