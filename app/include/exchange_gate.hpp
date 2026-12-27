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
    static constexpr float center_m = 0.05f;              // 连续居中才全开（偏离 5cm 以内）
    static constexpr float half_m = 0.06f;                // 从关闭进入半开的偏差阈值
    static constexpr uint32_t confirm_us = 250'000U;      // 持续达到 250ms 就算有效
    static_assert(half_m >= center_m);

    GatePosition position = GatePosition::CLOSED;
    uint32_t last_us{}, tracking_start{}, center_start{};
    bool tracking{}, centered{};

    // 只在有效跟踪时调用。相机时间戳按无符号差值处理回绕。
    GatePosition update(const VisionFrame& frame, float distance)
    {
        // 纵向到位后才开始确认，离开范围立即关门并清空计时。
        if (!(frame.dx > 0.0f && frame.dx <= distance + distance_tolerance_m))
        {
            *this = {};
            return position;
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
            if (uint32_t(now - center_start) >= confirm_us)
            {
                position = GatePosition::FULL;
            }
        }
        else
        {
            centered = false;
            // 超出全开范围立即结束全开，原有半开触发条件保留。
            if (position == GatePosition::FULL ||
                (offset > half_m && uint32_t(now - tracking_start) >= confirm_us))
            {
                position = GatePosition::HALF;
            }
        }
        return position;
    }
};
