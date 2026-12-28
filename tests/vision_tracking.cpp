#include "vision.hpp"
#include <cassert>

static bool near(float a, float b)
{
    return std::fabs(a - b) < 1e-5f;
}

static void check_turn(float direction)
{
    VelocityHistory history;
    const float speed = direction * 0.5f;
    for (unsigned i = 0; i < 560; ++i)
    {
        history.push(i * 1000, speed);
    }
    TargetVelocityEstimator e;
    VisionFrame f{};
    f.status = 1;
    f.received_us = 300000;
    f.sequence = 1;
    f.image_time_us = UINT32_MAX - 100000U;
    e.update(f, history);
    auto step = [&](float target, uint32_t dt_us = 20000)
    {
        f.dy += (speed - target) * (dt_us * 1e-6f);
        f.received_us += dt_us;
        f.image_time_us += dt_us;
        ++f.sequence;
        e.update(f, history);
        assert(e.valid);
        return e.turn_risk;
    };
    for (int i = 0; i < 10; ++i)
    {
        assert(!step(speed));
    }

    const auto steady = e;
    const auto first = f;
    // 10 ms 内 5 mm 跳动会让原始框速瞬间归零，后门等待更多位移证据。
    assert(!step(0.0f, 10000));
    assert(e.filtered_velocity * direction > 0.40f);
    assert(step(0.0f, 10000));
    e = steady;
    f = first;
    // 仍同向但连续减速。重复处理一帧不能当成第二次减速。
    assert(!step(direction * 0.32f));
    e.update(f, history);
    assert(!e.turn_risk);
    assert(step(direction * 0.20f));
    assert(std::fabs(f.dy) < 0.05f);
    assert(!step(speed));
    e = steady;
    f = first;
    assert(step(0.0f));
    e = steady;
    f = first;
    // 10 ms 的反向证据不足，重读同一帧不确认。下一帧回弹则取消。
    assert(step(-speed, 10000));
    assert(e.reversal_pending && e.filtered_velocity * direction > 0.0f);
    e.update(f, history);
    assert(e.reversal_pending && e.filtered_velocity * direction > 0.0f);
    step(speed, 10000);
    assert(!e.reversal_pending && e.filtered_velocity * direction > 0.0f);
    e = steady;
    f = first;
    assert(step(-speed, 10000));
    assert(step(-speed, 10000));
    assert(!e.reversal_pending && e.filtered_velocity * direction < -0.20f);
    e = steady;
    f = first;
    // 20 ms 从 +0.5 到 -0.5（或相反），位置证据充分，首帧响应。
    assert(step(-speed));
    assert(!e.reversal_pending && e.filtered_velocity * direction < -0.30f);
    e.predict(f, history, f.received_us, 0);
    assert(e.turn_risk && !e.prediction_used && near(e.predicted_dy, f.dy));
    e.reset();
    assert(!e.turn_risk && !e.valid && e.gate_speed == 0.0f);
}

int main()
{
    check_turn(1.0f);
    check_turn(-1.0f);
    VelocityHistory h;
    float x = 0;
    assert(!h.displacement(1, 2, x));
    for (unsigned i = 0; i <= 500; ++i)
    {
        h.push(i * 1000, i * 0.001f);
    }
    assert(!h.displacement(180000, 190000, x));
    assert(h.displacement(300500, 320500, x) && near(x, 0.00621f));
    assert(!h.displacement(499000, 506000, x));

    // 300 至 320 ms 车速均值 0.31，目标速度 0.5，收包时车速为 0.4。
    VisionFrame f{};
    f.status = 1;
    f.sequence = 1;
    f.received_us = 380000;
    f.age_ms = 77; // 加上 2 ms 传输和当前 1 ms 校准，共 80 ms
    f.image_time_us = UINT32_MAX - 9999;
    TargetVelocityEstimator e;
    assert(e.update(f, h) == 0 && !e.valid);
    f.sequence++;
    f.received_us += 20000;
    f.image_time_us += 20000;
    f.dy = -0.0038f;
    e.update(f, h);
    assert(e.valid && near(e.aligned_left_velocity, 0.31f) && near(e.raw_velocity, 0.5f));
    e.predict(f, h, 400000, 0);
    assert(!e.prediction_used && near(e.chassis_shift, 0.0288f));
    const float saved = e.filtered_velocity;
    e.filtered_velocity = 0.5f;
    e.predict(f, h, 400000, 0);
    assert(e.prediction_used && near(e.correction_left, 0.0056f));
    e.predict(f, h, 420000, 0);
    assert(e.prediction_used && near(e.correction_left, 0.00325f));
    const float at100 = e.correction_left;
    e.predict(f, h, 421000, 0);
    assert(e.prediction_used && std::fabs(e.correction_left - at100) < 0.0002f);
    e.predict(f, h, 440000, 0);
    assert(!e.prediction_used && e.correction_left == 0);
    e.predict(f, h, 400000, 0.25f);
    assert(near(e.correction_left, 0.0028f));
    e.predict(f, h, 400000, 0);
    e.filtered_velocity = saved;
    assert(near(e.predicted_dy, f.dy - e.correction_left));
    e.predict(f, h, 400000, 0.5f);
    assert(!e.prediction_used && e.correction_left == 0);

    f.sequence++;
    f.received_us += 20000;
    f.image_time_us += 20000;
    f.dy += 0.0166f;
    e.update(f, h);
    e.predict(f, h, 420000, 0);
    assert(near(e.raw_velocity, -0.5f) && !e.prediction_used);
    h.push(510000, 0);
    assert(!h.displacement(499000, 510000, x));

    VisionControlConfig cfg{0.27f, 3, 10, 3, 0.45f, 0.75f, 0.6f, 0.05f, 0.03f};
    f.dx = cfg.distance;
    f.dy = -0.04f;
    auto a = calculate_vision_velocity(f, cfg);
    auto b = calculate_vision_velocity(f, cfg, 0, 0.02f);
    assert(b.left > a.left && b.forward == a.forward && b.yaw == a.yaw);
    assert(a.arrived && b.arrived && a.can_unload == b.can_unload);
}
