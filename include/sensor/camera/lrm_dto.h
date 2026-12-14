//
// Created by jinsung on 12/14/26.
//

#ifndef GUREUMI_JETSON_LRM_DTO_H
#define GUREUMI_JETSON_LRM_DTO_H
#include <string>
struct LrmDTO {
    std::string data_type;
    std::string device_id;
    int lrm_distance_mm_;
};
#endif //GUREUMI_JETSON_LRM_DTO_H
