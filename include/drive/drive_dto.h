#ifndef GUREUMI_JETSON_DRIVE_DTO_H
#define GUREUMI_JETSON_DRIVE_DTO_H

#include <cstdint>
#include <string>

struct DriveDTO {
    // 좌우 바퀴 엔코더 카운트
    std::string drive_mode;
    std::uint16_t left_encoder_count;
    std::uint16_t right_encoder_count;
    std::uint32_t stm32_timestamp_ms;
    double left_speed_m_s;
    double right_speed_m_s;
    double total_distance_m;
};

#endif // GUREUMI_JETSON_DRIVE_DTO_H
