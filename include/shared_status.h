//
// Created by jinsung on 12/6/26.
//

#ifndef GUREUMI_JETSON_ROBOT_STATUS_H
#define GUREUMI_JETSON_ROBOT_STATUS_H
#include <string>

struct SharedStatus {
    int jetson_status = 1;
    std::string mode = "manual";
};

class shared_status {
public:
};


#endif //GUREUMI_JETSON_ROBOT_STATUS_H
