#include "vision.hpp"
#include <cassert>

static bool near(float a, float b)
{
    return std::fabs(a - b) < 1e-5f;
}

int main()
{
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
