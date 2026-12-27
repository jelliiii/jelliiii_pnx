#include "msg.hpp"
#include "remoter.hpp"

struct ChassisCommand
{
    float vx;
    float vy;
    float wz;
    bool forward;
    bool backward;
    bool left;
    bool right;
    bool r1 = false;
    bool l1 = false;
    bool l2 = false;
    bool valid = false;
    uint32_t time_us = 0;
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

struct CollectorCommand
{
    bool collect = false;
    bool anticollect = false;
    bool shovel_dump = false;
    bool gate_open = false;

    bool valid = false;
    uint32_t time_us = 0;
};

inline msg::topic<CollectorCommand> collector_cmd_topic{};