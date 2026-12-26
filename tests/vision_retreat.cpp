#include "vision.hpp"
#include <cassert>

int main()
{
    VisionControlConfig cfg{0.27f, 3, 10, 3, 0.45f, 1.2f, 0.6f, 0.05f, 0.03f};
    VisionFrame f{};
    f.dyaw = 45;
    f.dx = cfg.distance;
    assert(calculate_vision_velocity(f, cfg).forward == 0);
    f.dx = 0.23f;
    auto v = calculate_vision_velocity(f, cfg);
    assert(std::fabs(v.forward - 0.16f) < 1e-6f);
    v.left = -1.2f;
    v.yaw = 0.6f;
    reserve_retreat_speed(v, 0.9375f, 0.294f);
    assert(std::fabs(v.forward - 0.16f) < 1e-6f);
    assert(std::fabs(v.forward - v.left + 0.294f * v.yaw - 0.9375f) < 1e-6f);
    assert(std::fabs(v.left + 2 * v.yaw) < 1e-6f);
    f.dx = 0.31f;
    v = calculate_vision_velocity(f, cfg);
    assert(std::fabs(v.forward + 0.096f) < 1e-6f);
    const auto before = v;
    reserve_retreat_speed(v, 0.9375f, 0.294f);
    assert(v.left == before.left && v.yaw == before.yaw && v.forward == before.forward);
}
