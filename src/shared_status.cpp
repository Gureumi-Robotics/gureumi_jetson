//
// Created by jinsung on 12/9/26.
//

#include "../include/shared_status.h"

SharedStatus shared_status::to_dto() const {
    SharedStatus dto{};
    dto.jetson_status = jetson_status_;
    dto.stm32_status = stm32_status_;
    dto.mode = mode_;
    dto.total_distance_m = total_distance_m_;
    dto.left_speed_m_s = left_speed_m_s_;
    dto.right_speed_m_s = right_speed_m_s_;

    return dto;
}

std::string shared_status::get_mode() const {
    return mode_;
}

void shared_status::set_mode(const std::string &mode) {
    mode_ = mode;
}

void shared_status::record_stm32_heartbeat() {
    last_stm32_heartbeat_ = std::chrono::steady_clock::now();
    stm32_status_ = 1;
}

void shared_status::check_stm32_timeout() {
    const auto elapsed = std::chrono::steady_clock::now() - last_stm32_heartbeat_;
    if (stm32_status_ == 1 && elapsed >= std::chrono::seconds(5)) {
        stm32_status_ = 0;
    }
}

void shared_status::set_total_distance_m(double distance) {
    total_distance_m_ = distance;
}

void shared_status::set_wheel_speeds(double left_speed, double right_speed) {
    left_speed_m_s_ = left_speed;
    right_speed_m_s_ = right_speed;
    is_moving_ = (left_speed != 0.0 || right_speed != 0.0);
}

void shared_status::add_distance_m(double distance) {
    total_distance_m_ += distance;
}
