#pragma once
#include <stdint.h>
#include "status.hpp"

#pragma pack(1) // 强制 1 字节对齐，极其重要！

// 参数待调
struct VisionControlConfig
{
    float distance = 0.010f;

    float kp_forward = 5.0f;
    float kp_left = 10.0f;
    float kp_angle = 3.0f;

    float max_linear_speed = 0.50f;
    float max_angular_speed = 0.50f;

    float position_tolerance = 0.5f;
    float angle_tolerance = 0.3f;
};

struct VisionCommand
{
    uint8_t header;   // 帧头，固定为 0xA5
    uint8_t status;   // 1:exchange 2:exit 视觉状态 (VisionStatus)
    uint8_t checksum; // 校验和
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

struct AutoVelocity
{
    float forward;
    float left;
    float yaw;

    bool arrived;    // 满足开门条件
    bool can_unload; // 可以继续保持开门
};

class TargetVelocityEstimator
{
public:
    // 原始估计速度
    float raw_velocity = 0.0f;

    // 滤波后的估计速度
    float filtered_velocity = 0.0f;

    // 视觉相对速度，已转换到车身left方向
    float relative_velocity = 0.0f;

    // 视觉帧间隔，单位s
    float dt = 0.0f;

    // 估计是否有效
    bool valid = false;

    float update(float dy, float chassis_left_velocity, uint32_t frame_time_us, uint32_t frame_id);

    void reset();

private:
    float last_dy = 0.0f;

    uint32_t last_time_us = 0;
    uint32_t last_frame_id = 0;

    bool initialized = false;
};

AutoVelocity calculate_vision_velocity(VisionFrame& frame, VisionControlConfig& config,
    float feedforward_left = 0.0f);
pnxtypes::status vision_start();
bool vision_read(VisionFrame& output, uint32_t& rx_time_us, uint32_t& frame_id);
void vision_send(int command);
#pragma pack()