#pragma once
#include <stdint.h>
#include "status.hpp"
#include "vision_rx.hpp"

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
    uint8_t status;   // 0:exchange 1:exit
    uint8_t checksum; // 校验和
};

static_assert(sizeof(VisionCommand) == 3);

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

    float update(float dy, float chassis_left_velocity, uint32_t image_time_us, uint32_t frame_id);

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
bool vision_read(VisionFrame& output);
void vision_send(int command);
