//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ROBOT_STATUS_H
#define GUREUMI_JETSON_ROBOT_STATUS_H
#include <atomic>
#include <chrono>
#include <string>

struct SharedStatus {
    int jetson_status;
    int stm32_status;
    std::string mode;

    double total_distance_m;
    double left_speed_m_s;
    double right_speed_m_s;
};

class shared_status {
public:
    SharedStatus to_dto() const;

    std::string get_mode() const;

    void set_mode(const std::string &mode);

    void add_distance_m(double distance);

    void set_total_distance_m(double distance);

    void set_wheel_speeds(double left_speed_m_s, double right_speed_m_s);

    void record_stm32_heartbeat();

    void check_stm32_timeout();

    std::atomic<bool> is_moving_ = false;

private:
    // 추가 코드: 로봇의 현재 상태와 초기값
    int jetson_status_ = 1;
    int stm32_status_ = 0;
    std::string mode_ = "manual";

    double total_distance_m_ = 0.0;
    double left_speed_m_s_ = 0.0;
    double right_speed_m_s_ = 0.0;
    std::chrono::steady_clock::time_point last_stm32_heartbeat_{};
};


#endif //GUREUMI_JETSON_ROBOT_STATUS_H
