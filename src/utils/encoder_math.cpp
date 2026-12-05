//
// Created by jinsung on 12/6/26.
//

#include "../../include/utils/encoder_math.h"
#include <boost/algorithm/string.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/math/constants/constants.hpp>


#include "../../include/http/http_client.h"

EncoderSample parse_encoder_line(const std::string &line) {
    std::vector<std::string> parts;
    boost::split(parts, line, boost::is_any_of(","));

    // ex =  encoder,left,123,right,456,ms,5000
    EncoderSample sample{};
    sample.left_encoder = boost::lexical_cast<std::uint16_t>(parts[2]);
    sample.right_encoder = boost::lexical_cast<std::uint16_t>(parts[4]);
    sample.ms = boost::lexical_cast<std::uint32_t>(parts[6]);
    return sample;
}


EncoderSample calculate_wheel_motion(const std::string &line, const RobotSettings &settings) {
    // ex = 8.25cm
    const double wheel_radius_cm = settings.wheel_radius_cm;
    // ex = 16.5cm
    const double wheel_diameter_cm = wheel_radius_cm * 2.0;
    // ex = 51.84cm
    const double wheel_circumference_cm = wheel_diameter_cm * boost::math::constants::pi<double>();

    // stm32의 엔코더 값과 측정 시간 읽기
    const EncoderSample current = parse_encoder_line(line);

    return current;
};
