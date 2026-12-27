#include "exchange_gate.hpp"
#include <cassert>

int main()
{
    using P = GatePosition;
    ExchangeGate gate{};
    VisionFrame frame{};
    frame.dx = 0.28f;
    frame.image_time_us = UINT32_MAX - 150000U;
    auto step = [&](float dy, uint32_t dt = 100000U)
    {
        frame.image_time_us += dt;
        frame.dy = dy;
        return gate.update(frame, 0.27f);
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
}
