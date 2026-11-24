#include "msg.hpp"
#include "remoter.hpp"

struct ChassisCommand
{
    float vx;
    float vy;
    float wz;
};

inline msg::topic<ChassisCommand> chassis_cmd_topic{};

struct ShootCommand
{
    remotes::sw_state right_sw = remotes::sw_state::up;
    float right_y = 0.0f; // -1～1
    bool valid = false;   // 遥控数据是否有效
    uint32_t time_us = 0; // 发布时间，用于检查发布线程是否停止
};

inline msg::topic<ShootCommand> shoot_cmd_topic{};