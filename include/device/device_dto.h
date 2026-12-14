#ifndef GUREUMI_JETSON_DEVICE_DTO_H
#define GUREUMI_JETSON_DEVICE_DTO_H

struct DeviceDTO {
    int jetson_status;
    int stm32_status;
    // 1초 전달 데이터 수신 확인
    bool lidar_connected;
    // 라이다 건강 상태 | 정상(0), 경고(1), 오류(2)
    int lidar_status;
    int lidar_error_code;
    // camera 연결 여부
    bool camera_connected;
    // camera 온도 조회 상태
    int camera_temperature_status;
};

#endif // GUREUMI_JETSON_DEVICE_DTO_H
