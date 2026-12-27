#pragma once

namespace heading
{
void start();
// 底盘线程读取最近一次有效航向，单位 rad。
bool read_yaw(float& yaw);
// 在底盘线程每周期调用。返回附加角速度 rad/s，不修改上层指令。
float update(float vx, float vy, float wz, bool feedback_valid, bool exchange, float yaw_limit, bool imu_enabled);
}
