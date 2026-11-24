#pragma once
#include <stdint.h>

#pragma pack(1) // 强制 1 字节对齐，极其重要！

enum class VisionStatus : uint8_t
{
    LOST = 0,     // 没找到目标
    TRACKING = 1, // 找到并正在追踪
    ARRIVED = 2   // 已经到达打卡位置
};

struct VisionFrame
{
    uint8_t header;   // 帧头，固定为 0xA5
    uint8_t status;   // 视觉状态 (VisionStatus)
    float dx;         // 纵向距离：目标在车正前方多少米 (正数向前)
    float dy;         // 横向距离：目标在车左侧还是右侧多少米 (建议规定正数向左)
    float dyaw;       // 偏航角：目标相对车头的偏角，单位度 (建议规定正数向左)
    uint8_t checksum; // 校验和
};

#pragma pack()