#include "heading.hpp"
#include "attitude.hpp"
#include "bmi088.hpp"
#include "main.h"
#include <algorithm>
#include <cmath>

namespace heading
{
// 假定 C 板水平正装，正向旋转时 gyro.z 与底盘 wz 同号。
constexpr float YAW_SIGN = 1.0f;
constexpr float KP = 3.0f;
constexpr float KD = 0.18f;
constexpr float MAX_WZ = 0.20f; // rad/s
constexpr float MIN_SPEED = 0.03f; // m/s
constexpr uint32_t MAX_AGE_MS = 20;

constexpr float MAX_ERROR = 0.05f; // 限制视觉转向未执行的累积偏差，约 2.9 度
constexpr uint32_t PAUSE_MS = 250;

static float wrap(float angle)
{
    constexpr float pi = 3.14159265f;
    if (angle > pi) return angle - 2 * pi;
    if (angle < -pi) return angle + 2 * pi;
    return angle;
}

struct Debug
{
    bool ready = false;
    bool locked = false;
    float yaw = 0;
    float target = 0;
    float rate = 0;
    float error = 0;
    float correction = 0;
};
Debug debug{};
static msg::subscriber<imu::attitude::state> sub;
static imu::attitude::state sample{};
static bool started = false;

void start()
{
    if (!started && imu::start_bmi088() == pnxtypes::status::ok)
    {
        sub = imu::attitude::output.subscribe();
        started = true;
    }
}

bool read_yaw(float& yaw)
{
    if (!debug.ready || HAL_GetTick() - sample.received_ms > MAX_AGE_MS)
    {
        return false;
    }
    yaw = debug.yaw;
    return true;
}

float update(float vx, float vy, float wz, bool feedback_valid, bool exchange, float yaw_limit, bool imu_enabled)
{
    if (started)
    {
        (void)sub.read(sample); // 无新帧时保留上次样本，时间戳限制有效期
    }
    const uint32_t now = HAL_GetTick();
    static uint32_t previous_ms = 0;
    static bool last_exchange = false;
    static uint32_t last_motion_ms = 0;
    static float previous_wz = 0;
    const uint32_t dt_ms = now - previous_ms;
    if (dt_ms > MAX_AGE_MS || exchange != last_exchange)
    {
        debug.locked = false;
    }
    previous_ms = now;
    last_exchange = exchange;
    const float advance = previous_wz * (dt_ms * 0.001f);
    previous_wz = 0;
    debug.ready = started && sample.online && sample.stage == imu::attitude::phase::running &&
        sample.result == pnxtypes::status::ok && now - sample.received_ms <= MAX_AGE_MS &&
        std::isfinite(sample.yaw) && std::isfinite(sample.gyro.z);
    debug.yaw = debug.ready ? YAW_SIGN * sample.yaw : 0.0f;
    debug.rate = debug.ready ? YAW_SIGN * sample.gyro.z : 0.0f;
    debug.correction = 0;
    debug.error = 0;
    const bool translating = vx * vx + vy * vy >= MIN_SPEED * MIN_SPEED;
    const bool stopped = vx == 0 && vy == 0 && wz == 0;
    if (!imu_enabled || !debug.ready || !feedback_valid || (!exchange && (wz != 0 || !translating)))
    {
        debug.locked = false;
        debug.target = debug.yaw;
        return 0;
    }
    // 换向过零保留短时参考，但任何停车指令都禁止主动旋转。
    if (stopped && (!debug.locked || now - last_motion_ms >= PAUSE_MS))
    {
        debug.locked = false;
        debug.target = debug.yaw;
        return 0;
    }
    if (!stopped)
    {
        last_motion_ms = now;
    }
    if (!debug.locked)
    {
        debug.target = debug.yaw;
        debug.locked = true;
    }
    else if (exchange)
    {
        // 上一周期的视觉指令决定期望航向变化，不能将 IMU 补偿本身再积分。
        const float delta = wrap(debug.target + advance - debug.yaw);
        debug.target = wrap(debug.yaw + std::clamp(delta, -MAX_ERROR, MAX_ERROR));
    }
    debug.error = wrap(debug.target - debug.yaw);
    if (stopped)
    {
        return 0;
    }
    previous_wz = wz;
    const float pd = KP * debug.error + KD * (wz - debug.rate);
    debug.correction = std::clamp(pd, -MAX_WZ, MAX_WZ);
    if (exchange)
    {
        const float limit = std::max(0.0f, yaw_limit);
        debug.correction = std::clamp(wz + debug.correction, -limit, limit) - wz;
    }
    return debug.correction;
}
}
