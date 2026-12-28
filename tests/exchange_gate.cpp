#include "exchange_gate.hpp"
#include <cassert>

int main()
{
    using P = GatePosition;
    ExchangeGate gate{};
    VisionFrame frame{};
    frame.dx = 0.28f;
    constexpr uint32_t step_us = (ExchangeGate::confirm_us + 2U) / 3U;
    constexpr uint32_t last_us = ExchangeGate::confirm_us - 2U * step_us;
    constexpr float off_center = (ExchangeGate::center_m + ExchangeGate::half_m) * 0.5f;
    constexpr float outside = ExchangeGate::half_m + 0.01f;
    frame.image_time_us = UINT32_MAX - 2U * step_us;
    auto step = [&](float dy, uint32_t dt = step_us, bool motion_ok = true)
    {
        frame.image_time_us += dt;
        frame.dy = dy;
        return gate.update(frame, 0.27f, motion_ok);
    };
    assert(step(0) == P::CLOSED);
    assert(step(0, 0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(off_center) == P::CLOSED);
    assert(step(-outside) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::FULL);
    assert(step(-0.04f) == P::FULL);
    assert(step(off_center) == P::HALF);
    assert(step(0, 180000U) == P::CLOSED);
    gate = {};
    assert(step(outside) == P::CLOSED);
    frame.dx = 0.286f;
    for (int i = 0; i < 5; ++i)
    {
        assert(step(outside) == P::CLOSED);
        assert(step(0) == P::CLOSED);
    }
    frame.dx = 0.28f;
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::FULL);
    frame.dx = 0.286f;
    assert(step(0) == P::CLOSED);
    frame.dx = 0.26f;
    assert(step(outside) == P::CLOSED);
    assert(step(outside) == P::CLOSED);
    assert(step(outside) == P::CLOSED);
    assert(step(outside) == P::HALF);
    frame.dx = 0;
    assert(step(outside) == P::CLOSED);

    // 实测仍居中，但在开门临界帧减速，不允许带着之前的居中时间开门。
    frame.dx = 0.27f;
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0, last_us, false) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0, last_us) == P::FULL);
    // 两帧间速度变化也能关门。拦截期间不能半开。
    assert(step(0, 0, false) == P::CLOSED);
    // 返程恢复可并行确认，但速度未通过前即使居中够久也要关门。
    frame.dy = 0.0f;
    for (int i = 0; i < 5; ++i)
    {
        frame.image_time_us += step_us;
        assert(gate.update(frame, 0.27f, true, true) == P::CLOSED);
    }
    assert(step(0) == P::FULL);
    assert(step(0, 0, false) == P::CLOSED);
    for (int i = 0; i < 5; ++i)
    {
        assert(step(0.08f, 100000, false) == P::CLOSED);
    }
    assert(ExchangeGate::motion_safe(0, 0, 0, 0.15f));
    assert(!ExchangeGate::motion_safe(0, NAN, 0, 0.15f));
    assert(!ExchangeGate::motion_safe(0, 0, NAN, 0.15f));
    assert(!ExchangeGate::motion_safe(0, 0, 0, NAN));
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float dy = sign * (ExchangeGate::center_m - 0.02f);
        const float edge = sign * (ExchangeGate::center_m - 0.01f);
        const float speed = sign * 0.10f;
        assert(ExchangeGate::motion_safe(dy, dy, speed, 0.15f));
        assert(!ExchangeGate::motion_safe(dy, edge, speed, 0.15f));
        assert(ExchangeGate::motion_safe(dy, edge, -speed, 0.15f));
        assert(!ExchangeGate::motion_safe(dy, sign * off_center, -speed, 0.15f));
        assert(!ExchangeGate::motion_safe(0, 0, sign * 0.26f, 0.15f));
    }
}
