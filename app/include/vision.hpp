#pragma once
#include <stdint.h>
#include "status.hpp"
#include "vision_rx.hpp"
#include "velocity_history.hpp"

// 参数待调
struct VisionControlConfig
{
    float distance = 0.010f;

    float kp_forward = 5.0f;
    float kp_left = 10.0f;
    float kp_angle = 3.0f;

    float max_forward_speed = 0.25f; // 纵向 m/s
    float max_left_speed = 0.75f;    // 横向 m/s
    float max_angular_speed = 0.50f;

    float position_tolerance = 0.5f;
    float angle_tolerance = 0.3f;
    float kp_retreat = 5.0f;           // 过近时远离兑换框
    float forward_deadzone_m = 0.008f; // 纵向死区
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
enum class FollowState
{
    LOST,
    TRACKING,
    COAST
};

struct FollowContext
{
    FollowState state = FollowState::LOST;

    // 最后一次有效视觉信息
    float last_left_position = 0.0f;
    float last_relative_velocity = 0.0f;
    float last_target_velocity = 0.0f;

    uint64_t last_seen_us = 0;

    uint32_t last_sequence = 0;

    bool direction_valid = false;

    // 短时追踪信息
    uint64_t coast_start_us = 0;

    float coast_direction = 0.0f;
    float coast_distance = 0.0f;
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

    float aligned_left_velocity = 0;
    float target_shift = 0;
    float chassis_shift = 0;
    float predicted_dy = 0;
    float correction_left = 0;
    bool prediction_used = false;

    float update(const VisionFrame& frame, const VelocityHistory& history);
    void predict(const VisionFrame& frame, const VelocityHistory& history, uint64_t now, float yaw_rate);

    void reset();

private:
    float last_dy = 0.0f;

    uint32_t last_time_us = 0;
    uint32_t last_frame_id = 0;

    bool initialized = false;
    bool suppress_prediction = true;
    uint8_t abnormal_count = 0;
    uint8_t fast_filter_count = 0;

    float fast_filter_tau = 0.020f;
};

AutoVelocity calculate_vision_velocity(VisionFrame& frame, VisionControlConfig& config,
    float feedforward_left = 0.0f, float correction_left = 0.0f);
void reserve_retreat_speed(AutoVelocity& v, float wheel_limit_mps, float arm_m);
pnxtypes::status vision_start();
bool vision_read(VisionFrame& output);
void vision_send(int command);
