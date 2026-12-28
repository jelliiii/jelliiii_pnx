#pragma once

#include "vision_rx.hpp"

enum class GatePosition : uint8_t
{
    CLOSED,
    HALF,
    FULL
};
void rear_gate_set_position(GatePosition position);
void rear_gate_shake(uint32_t elapsed_us); // 后半程累计全开时间

struct ExchangeGate
{
    static constexpr float distance_tolerance_m = 0.015f; // 允许比目标距离远 1.5 cm（纵向距离）
    static constexpr float center_m = 0.06f;              // 连续居中才全开（偏离 6cm 以内）
    static constexpr float half_m = 0.08f;                // 从关闭进入半开的偏差阈值
    static constexpr uint32_t confirm_us = 100'000U;      // 持续达到 100ms 就算有效
    static constexpr float max_speed_error = 0.25f;       // 车框横向速度差，m/s
    static_assert(half_m >= center_m);

    GatePosition position = GatePosition::CLOSED;
    uint32_t last_us{}, tracking_start{}, center_start{};
    bool tracking{}, centered{};

    // 车体向左为正，车比框快时车尾相机 dy 增大。预测只能否决开门。
    static bool motion_safe(float dy, float predicted_dy, float slip, float lead_s)
    {
        if (!std::isfinite(dy) || !std::isfinite(predicted_dy) || !std::isfinite(slip) ||
            !std::isfinite(lead_s) || lead_s < 0.0f || std::fabs(slip) > max_speed_error)
        {
            return false;
        }
        // 仍在靠近中心时沿用半开逻辑。已经居中则要求落料时也在范围内。
        const float limit = std::fmax(center_m, std::fabs(dy));
        return std::fabs(predicted_dy) <= limit && std::fabs(predicted_dy + slip * lead_s) <= limit;
    }

    // 只在有效跟踪时调用。相机时间戳按无符号差值处理回绕。
    GatePosition update(const VisionFrame& frame, float distance, bool motion_ok,
        bool confirming_speed = false)
    {
        // 先于重复帧检查，帧间车速变化也能立即关门。只重置开门确认，保留卸料累计。
        if (!motion_ok || !(frame.dx > 0.0f && frame.dx <= distance + distance_tolerance_m))
        {
            *this = {};
            return position;
        }

        // 同向恢复时允许同时验证速度和位置，但不得保留已经发出的全开指令。
        if (confirming_speed)
        {
            position = GatePosition::CLOSED;
        }
        const uint32_t now = frame.image_time_us;
        if (!tracking || uint32_t(now - last_us) >= VisionFrame::max_frame_age_us)
        {
            *this = {};
            tracking = true;
            tracking_start = now;
        }
        else if (now == last_us)
        {
            return position;
        }
        last_us = now;
        const float offset = std::fabs(frame.dy);
        if (offset <= center_m)
        {
            if (!centered)
            {
                centered = true;
                center_start = now;
            }
            if (!confirming_speed && uint32_t(now - center_start) >= confirm_us)
            {
                position = GatePosition::FULL;
            }
        }
        else
        {
            centered = false;
            // 超出全开范围立即结束全开，原有半开触发条件保留。
            if (!confirming_speed && (position == GatePosition::FULL ||
                    (offset > half_m && uint32_t(now - tracking_start) >= confirm_us)))
            {
                position = GatePosition::HALF;
            }
        }
        return position;
    }
};
