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
    float left_deadzone_m = 0.015f;
    bool project_yaw = true;
    float yaw_deadzone_rad = 0.015f; // 兑换默认转向死区，找卡时单独设置
    bool uniform = false;            // 小球匀速档用固定横向增益和匀速前馈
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

// 兑换和退出各自保存最后可信指令，后续无效包不能延长截止时间。
struct VisionDecay
{
    static constexpr uint64_t duration_us = 90000;
    uint64_t start_us{}, end_us{};
    AutoVelocity initial{};

    void record(const VisionFrame& frame, uint64_t now, const AutoVelocity& command)
    {
        const auto age = frame.total_age_us(now);
        start_us = end_us = now;
        if (age >= VisionFrame::max_frame_age_us)
        {
            return;
        }
        const auto remaining = VisionFrame::max_frame_age_us - age;
        end_us += remaining < duration_us ? remaining : duration_us;
        initial = command;
    }

    bool apply(uint64_t now, AutoVelocity& out) const
    {
        if (now < start_us || now >= end_us)
        {
            return false;
        }
        const float t = float(now - start_us) / float(end_us - start_us);
        const float factor = 1.0f - t * t;
        out = {};
        out.left = initial.left * factor;
        out.forward = initial.forward * factor;
        out.yaw = initial.yaw * factor;
        return true;
    }
};

enum class FollowState
{
    LOST,
    TRACKING,
    COAST,
    WAIT_REVERSE,
    REVERSE_SEARCH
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
    VisionDecay lateral_decay{}; // 仅允许上一拍可信的横移，失锁后禁用纵向和转向

    // 短时追踪信息
    uint64_t coast_start_us = 0;

    float coast_direction = 0.0f;
    float coast_distance = 0.0f;
    uint64_t wait_start_us = 0;
    uint64_t reverse_start_us = 0;
    float reverse_distance = 0.0f;
};

constexpr float MAX_TARGET_SPEED = 0.5f; // 兑换框最大水平速度 m/s

constexpr float MAX_RAW_SPEED = 1.2f; // 速度估计异常上限 m/s

struct PositionFilter
{
    static constexpr float noise_m = 0.012f; // 两帧测距差、轮滑和时间对齐误差余量
    VisionFrame reference{};
    VisionFrame candidate{};  // 仅用于与下一帧相互验证
    VisionFrame pair_start{}; // 本次通过的两帧中的第一帧，同步给速度估计器
    uint32_t sequence{}, rejects{};
    float residual_m{}, limit_m{};
    bool accepted{}, locked{}, history_missing{};

    bool update(const VisionFrame& frame, const VelocityHistory& history, bool uniform = false);
};

// 小球档只用本轮已验收的图像判断静止和端点。方向按车头左侧为正。
struct BallTracking
{
    static constexpr float speed_mps = 0.50f;
    static constexpr float speed_tolerance = 0.20f; // 净位移折算平均速度允许偏差，m/s
    static constexpr float hold_tolerance = 0.25f;  // 已确认后给平滑速度留出滞回
    static constexpr uint32_t confirm_us = 100'000U;
    // 仅保留上一程方向用于判断换向。短暂停顿期间不按静止框投料。
    static constexpr uint32_t direction_hold_us = 1'200'000U;
    static constexpr uint32_t still_confirm_us = 500'000U; // 长于实测约 310 ms 的换向过程
    static constexpr float still_speed_mps = 0.14f;        // 平滑框速上限，另查净位移

    uint64_t turn_us{}; // 上次换向前最后一张匀速图像的本地曝光时间
    float speed{};      // 轮速补偿后的平滑框速
    int8_t direction{}; // 最近确认的匀速方向
    bool turned{};      // 本轮已观察到反向匀速段
    bool steady{};      // 当前仍在匀速段
    bool stationary{};  // 已连续确认静止，仍须排除刚停下的运动框

    float update(const VisionFrame& frame, float raw, float dt);
    void interrupt(bool discard_speed = false);
    bool can_feed(uint64_t now, uint32_t travel_us, uint32_t lead_us) const;
    bool rechecking_return(uint64_t now, uint32_t travel_us, uint32_t lead_us) const;

private:
    bool return_window(uint64_t now, uint32_t travel_us, uint32_t lead_us) const;
    int8_t candidate{};
    uint32_t since_us{};
    float travel_m{};
    uint64_t last_steady_us{}, last_received_us{};
    uint32_t still_since_us{};
    float still_offset_m{};
    bool checking_still{};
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
    float gate_speed = 0.0f; // 仅后门使用的平滑框速，车体左向为正，m/s
    bool turn_risk = false; // 本帧急停、反向或明显减速，仅供后门判断
    bool reversal_pending = false; // 弱反向证据，等下一张图确认

    float update(const PositionFilter& filter, const VelocityHistory& history,
        BallTracking* ball = nullptr);
    float update(const VisionFrame& frame, const VelocityHistory& history,
        BallTracking* ball = nullptr);
    void predict(const VisionFrame& frame, const VelocityHistory& history, uint64_t now, float yaw_rate);

    void reset();

private:
    float last_dy = 0.0f;

    uint32_t last_time_us = 0;
    uint32_t last_frame_id = 0;

    bool initialized = false;
    bool suppress_prediction = true;
    float slowing_m = 0.0f;
    bool stop_pending = false;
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
