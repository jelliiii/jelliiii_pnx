#include "vision.hpp"
#include <cassert>

static void check_recovery()
{
    VelocityHistory h;
    for (unsigned i = 0; i < 320; ++i)
    {
        h.push(i * 1000, 0.5f);
    }
    VisionFrame f{};
    f.status = 1;
    f.dx = 0.224f;
    f.received_us = 40000;
    f.image_time_us = UINT32_MAX - 50000U;
    PositionFilter filter{};
    TargetVelocityEstimator estimator{};
    auto step = [&](float dy)
    {
        ++f.sequence;
        f.image_time_us += 33000U;
        f.received_us += 33000U;
        f.dy = dy;
        const bool ok = filter.update(f, h);
        estimator.update(filter, h);
        assert(estimator.valid == ok);
        return ok;
    };

    assert(!step(0));
    assert(step(0));
    assert(!step(0.08f)); // 单帧跳变不改基准，恢复时直接用原参考帧
    assert(step(0) && filter.pair_start.sequence == 2);
    assert(std::fabs(estimator.raw_velocity - 0.5f) < 1e-5f);
    assert(std::fabs(estimator.dt - 0.066f) < 1e-5f);

    assert(step(0.0165f)); // 噪声恰好抵消自身位移，旧基准被污染
    assert(!step(0));
    assert(!filter.update(f, h)); // 重读同一张图不能确认
    assert(!estimator.valid && filter.reference.sequence == 5);
    assert(step(0) && filter.pair_start.sequence == 6);
    assert(std::fabs(estimator.dt - 0.033f) < 1e-5f);
    assert(std::fabs(estimator.raw_velocity - 0.5f) < 1e-5f);
    assert(estimator.filtered_velocity > 0.0f);

    assert(!step(0.1f));
    ++f.generation;
    assert(!step(0.1f)); // 不跨代
    h.clear();
    assert(!step(0.1f) && filter.history_missing);
}

static void check_lateral_decay()
{
    FollowContext follow{};
    VisionFrame f{};
    f.sequence = 1;
    f.received_us = 100000;
    f.age_ms = 60;
    AutoVelocity lateral{};
    lateral.left = -0.5f;
    follow.lateral_decay.record(f, 133000, lateral);

    AutoVelocity v{0.1f, 0.2f, 0.3f, true, true};
    assert(follow.lateral_decay.apply(134000, v));
    assert(v.forward == 0 && v.yaw == 0 && !v.arrived && !v.can_unload);
    const float start = v.left;
    assert(follow.lateral_decay.apply(166000, v) && v.left > start && v.left < 0);
    assert(!follow.lateral_decay.apply(188000, v)); // 60 + 2 + 88 ms，旧图到期
    follow = {};
    assert(!follow.lateral_decay.apply(134000, v));
}

int main()
{
    check_recovery();
    check_lateral_decay();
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
