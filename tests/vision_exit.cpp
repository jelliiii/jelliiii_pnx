#include "vision.hpp"
#include <cassert>
#include <cmath>

int main()
{
    VisionControlConfig cfg{};
    cfg.distance = 1.4875f;
    cfg.kp_forward = 3;
    cfg.forward_deadzone_m = 0;
    cfg.left_deadzone_m = .005f;
    cfg.project_yaw = false;
    VisionFrame pose{};
    pose.status = 3;
    pose.dx = cfg.distance;
    pose.dy = 0; // 已扣除横向中心
    auto v = calculate_vision_velocity(pose, cfg);
    assert(v.forward == 0 && v.left == 0);
    cfg.distance += .001f;
    assert(calculate_vision_velocity(pose, cfg).forward > 0);
    cfg.distance -= .002f;
    assert(calculate_vision_velocity(pose, cfg).forward < 0);
    pose.dyaw = 5;
    v = calculate_vision_velocity(pose, cfg);
    assert(v.yaw > 0 && v.left == 0);
    // 关闭位置投影时仍按 dyaw 转向，退出的小死区不应影响兑换。
    pose.dyaw = 0.5f;
    assert(calculate_vision_velocity(pose, cfg).yaw == 0);
    cfg.yaw_deadzone_rad = 0.25f * (3.14159265f / 180.0f);
    v = calculate_vision_velocity(pose, cfg);
    assert(v.yaw > 0 && v.left == 0);
    pose.dyaw = -0.5f;
    assert(calculate_vision_velocity(pose, cfg).yaw < 0);
    pose.dyaw = 359.5f;
    assert(calculate_vision_velocity(pose, cfg).yaw < 0);
    pose.dyaw = 0.2f;
    assert(calculate_vision_velocity(pose, cfg).yaw == 0);
    pose.dyaw = 45.0f;
    assert(calculate_vision_velocity(pose, cfg).yaw == cfg.max_angular_speed);
    pose.dy = .0046f;
    assert(calculate_vision_velocity(pose, cfg).left == 0);
    pose.dy = .006f;
    assert(calculate_vision_velocity(pose, cfg).left < 0);
    pose.dy = -.006f;
    assert(calculate_vision_velocity(pose, cfg).left > 0);

    VisionDecay decay{};
    AutoVelocity cmd{.30f, -.12f, .20f, true, true};
    pose.sequence = 1;
    pose.received_us = 100000;
    decay.record(pose, 120000, cmd);
    assert(decay.apply(140000, cmd) && cmd.forward > .28f && cmd.forward < .30f);
    assert(!cmd.arrived && !cmd.can_unload && cmd.left < 0 && cmd.yaw > 0);
    const float last = cmd.forward;
    assert(decay.apply(160000, cmd) && cmd.forward < last && cmd.forward > 0);
    assert(!decay.apply(210000, cmd));
    pose.age_ms = 120;
    decay.record(pose, 120000, cmd);
    assert(decay.apply(127999, cmd) && !decay.apply(128000, cmd));
    decay = {};
    assert(!decay.apply(120001, cmd));
}
