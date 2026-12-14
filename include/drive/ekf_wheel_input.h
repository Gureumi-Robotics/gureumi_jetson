#ifndef GUREUMI_JETSON_EKF_WHEEL_INPUT_H
#define GUREUMI_JETSON_EKF_WHEEL_INPUT_H

#include <cstdint>

// Jetson 내부 위치 추정용 EKF 입력 (서버 전송용 아님)
// 엔코더로 계산한 전후 속도와 수신 시각을 저장하고 /wheel/velocity 발행 시 중복을 확인한다.
struct EkfWheelInput {
    double linear_x_m_s = 0.0; // 전후 이동 속도
    std::int64_t received_ns = 0; // 수신 시각
    std::uint64_t sequence = 0; // 데이터 갱신 번호
};

#endif // GUREUMI_JETSON_EKF_WHEEL_INPUT_H
