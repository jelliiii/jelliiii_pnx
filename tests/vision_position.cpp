#include "vision.hpp"
#include <cassert>

int main()
{
    VelocityHistory h;
    for (unsigned i = 0; i < 320; ++i)
    {
        h.push(i * 1000, 0.8f, -0.3f);
    }
    VisionFrame f{};
    f.status = 1;
    f.image_time_us = UINT32_MAX - 30000U;
    f.received_us = 100000;
    f.age_ms = 50;
    PositionFilter filter{};
    auto step = [&](float dx, float dy)
    {
        ++f.sequence;
        f.received_us += 20000;
        f.image_time_us += 20000;
        f.dx = dx;
        f.dy = dy;
        return filter.update(f, h);
    };
    assert(!step(.30f, 0));
    auto first = f;
    assert(step(.294f, .026f)); // 车向左 0.8，框向右 0.5，纵向靠近
    TargetVelocityEstimator e;
    e.update(first, h);
    e.update(f, h);
    assert(e.valid && std::fabs(e.raw_velocity + .5f) < .0001f);
    assert(!step(.288f, .132f)); // 单帧多跳 8 cm
    assert(!filter.update(f, h) && filter.rejects == 1);
    assert(filter.reference.sequence == 2);
    assert(step(.282f, .078f));
    e.update(f, h);
    assert(e.valid && std::fabs(e.raw_velocity + .5f) < .0001f);
    assert(!step(.50f, .104f)); // 纵向误识别
    assert(step(.270f, .090f)); // 目标反向
    assert(!step(.264f, .5f));
    assert(!step(.258f, .5f));
    assert(!step(.252f, .5f));
    assert(!step(.246f, .5f));
    assert(!step(.240f, .5f));
    assert(!step(.234f, .5f) && !filter.locked);
    assert(step(.228f, .516f));
    ++f.generation;
    assert(!step(.222f, .532f));
    h.clear();
    assert(!step(.216f, .548f));

    // 6 ms 调度间隙前后的速度样本可插值，不能把旧速度外推 6 ms。
    h.push(1000, 0, 0);
    float distance{};
    assert(!h.displacement(1000, 7000, distance));
    h.push(7000, 1, -1);
    assert(h.displacement(1000, 7000, distance) && std::fabs(distance - .003f) < 1e-6f);
    assert(h.forward_displacement(1000, 7000, distance) && std::fabs(distance + .003f) < 1e-6f);
    h.push(18000, 1, -1);
    assert(!h.displacement(7000, 18000, distance));
}
