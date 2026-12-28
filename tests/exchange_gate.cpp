#include "exchange_gate.hpp"
#include <cassert>

int main()
{
    using P = GatePosition;
    ExchangeGate gate{};
    VisionFrame frame{};
    frame.dx = 0.28f;
    frame.image_time_us = UINT32_MAX - 150000U;
    auto step = [&](float dy, uint32_t dt = 100000U, bool motion_ok = true)
    {
        frame.image_time_us += dt;
        frame.dy = dy;
        return gate.update(frame, 0.27f, motion_ok);
    };
    assert(step(0) == P::CLOSED);
    assert(step(0, 0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0.055f) == P::CLOSED);
    assert(step(-0.07f) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::HALF);
    assert(step(0) == P::FULL);
    assert(step(-0.04f) == P::FULL);
    assert(step(0.055f) == P::HALF);
    assert(step(0, 180000U) == P::CLOSED);
    gate = {};
    assert(step(0.07f) == P::CLOSED);
    frame.dx = 0.286f;
    for (int i = 0; i < 5; ++i)
    {
        assert(step(0.07f) == P::CLOSED);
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
    assert(step(0.07f) == P::CLOSED);
    assert(step(0.07f) == P::CLOSED);
    assert(step(0.07f) == P::CLOSED);
    assert(step(0.07f) == P::HALF);
    frame.dx = 0;
    assert(step(0.07f) == P::CLOSED);

    // 实测仍居中，但在开门临界帧减速，不允许带着之前的居中时间开门。
    frame.dx = 0.27f;
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0, 50000, false) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0) == P::CLOSED);
    assert(step(0, 50000) == P::FULL);
    // 两帧间速度变化也能关门。拦截期间不能半开。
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
        const float dy = sign * 0.03f;
        const float speed = sign * 0.10f;
        assert(ExchangeGate::motion_safe(dy, dy, speed, 0.15f));
        assert(!ExchangeGate::motion_safe(dy, sign * 0.04f, speed, 0.15f));
        assert(ExchangeGate::motion_safe(dy, sign * 0.04f, -speed, 0.15f));
        assert(!ExchangeGate::motion_safe(dy, sign * 0.06f, -speed, 0.15f));
        assert(!ExchangeGate::motion_safe(0, 0, sign * 0.26f, 0.15f));
    }
}
