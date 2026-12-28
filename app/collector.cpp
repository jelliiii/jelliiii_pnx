#include "bsp_pwm.hpp"
#include "bsp_dwt.hpp"
#include "m2006.hpp"
#include "chassis.hpp"
#include "exchange_gate.hpp"
#include "dji_motor.hpp"
#include <algorithm>

using pnxtypes::status;

extern Chassis chassis;

namespace
{
constexpr auto servo_timer = bsp::peripherals::tim1;
constexpr uint32_t servo_period_us = 20'000U;

constexpr auto shovel_channel = bsp::pwm::channel::ch1;
constexpr auto gate_channel = bsp::pwm::channel::ch2;
// 按舵机规格及机械限位修改。
constexpr uint32_t min_pulse_us = 900;
constexpr uint32_t max_pulse_us = 2700;
constexpr uint32_t initial_pulse_us = 1500;

constexpr uint32_t gate_closed_us = 1400;
constexpr uint32_t gate_open_us = 2000;
constexpr uint32_t gate_half_us = gate_open_us * 0.8f + gate_closed_us * 0.2f;

// 自动兑换后半程，脉宽单位 µs。两档均限制在半开到全开之间，可在线调整。
static volatile uint32_t gate_shake_low_us = 1820U;
static volatile uint32_t gate_shake_high_us = 2000U;
static volatile uint32_t gate_shake_interval_us = 50'000U; // 每档保持时间，0 关闭抖动

constexpr uint32_t shovel_down_us = 1630;
constexpr uint32_t shovel_dump_us = 960;

// 无位置传感器，落下脉宽连续输出一段时间后才放行滚筒。
constexpr uint32_t shovel_settle_us = 150'000U;
constexpr uint32_t shovel_startup_us = 1'000'000U;
bool servo_ready = false;
uint64_t shovel_down_since = 0;
uint64_t servo_started_us = 0;
uint32_t current_shovel_pulse_us = shovel_down_us;
uint32_t target_shovel_pulse_us = shovel_down_us;
// 铲子调用移动的步长 (单位：微秒)，可更改
constexpr uint32_t STEP_US = 4;

} // namespace

pnxtypes::status collector_init(bsp::can::handle bus)
{
    servo_ready = false;
    shovel_down_since = 0;
    //  两个舵机共用 TIM1 的 20 ms 周期。
    auto result = bsp::pwm::set_period_us(servo_timer, servo_period_us);
    if (result != status::ok)
    {
        return result;
    }
    // 先设置初始脉宽，再启动 PWM。
    result = bsp::pwm::set_pulse_width_us(servo_timer, shovel_channel, shovel_down_us);
    if (result != status::ok)
    {
        return result;
    }

    result = bsp::pwm::set_pulse_width_us(servo_timer, gate_channel, gate_closed_us);
    if (result != status::ok)
    {
        return result;
    }
    result = bsp::pwm::start(servo_timer.instance, shovel_channel);
    if (result != status::ok)
    {
        return result;
    }

    result = bsp::pwm::start(servo_timer.instance, gate_channel);
    if (result != status::ok)
    {
        // 第二路启动失败，关闭已经启动的第一路。
        bsp::pwm::stop(servo_timer.instance, shovel_channel);
    }

    servo_ready = result == status::ok;
    servo_started_us = bsp::dwt::timeline_us();
    return result;
}

void shovel_set_dump(bool dump)
{
    target_shovel_pulse_us = dump ? shovel_dump_us : shovel_down_us;
}

void rear_gate_set_position(GatePosition position)
{
    uint32_t pulse = gate_closed_us;
    if (position == GatePosition::FULL)
    {
        pulse = gate_open_us;
    }
    else if (position == GatePosition::HALF)
    {
        pulse = gate_half_us;
    }
    bsp::pwm::set_pulse_width_us(servo_timer, gate_channel, pulse);
}

void rear_gate_shake(uint32_t elapsed_us)
{
    // 只改后门通道的脉宽。每档至少保持一个 PWM 周期，不阻塞底盘控制。
    const uint32_t interval = gate_shake_interval_us;
    if (interval < servo_period_us)
    {
        rear_gate_set_position(GatePosition::FULL);
        return;
    }

    const bool low = (elapsed_us / interval) % 2U == 0;
    const uint32_t pulse = low ? gate_shake_low_us : gate_shake_high_us;
    bsp::pwm::set_pulse_width_us(servo_timer, gate_channel,
        std::clamp(pulse, gate_half_us, gate_open_us));
}

void shovel_update()
{
    if (current_shovel_pulse_us < target_shovel_pulse_us)
    {
        current_shovel_pulse_us += STEP_US;
        // 防止越过目标值
        if (current_shovel_pulse_us > target_shovel_pulse_us)
        {
            current_shovel_pulse_us = target_shovel_pulse_us;
        }
    }
    else if (current_shovel_pulse_us > target_shovel_pulse_us)
    {
        current_shovel_pulse_us -= STEP_US;
        // 防止越过目标值
        if (current_shovel_pulse_us < target_shovel_pulse_us)
        {
            current_shovel_pulse_us = target_shovel_pulse_us;
        }
    }

    const auto result =
        bsp::pwm::set_pulse_width_us(servo_timer, shovel_channel, current_shovel_pulse_us);
    if (result != status::ok || current_shovel_pulse_us != shovel_down_us)
    {
        shovel_down_since = 0;
    }
    else if (!shovel_down_since)
    {
        shovel_down_since = bsp::dwt::timeline_us();
    }
}

bool shovel_down_ready()
{
    const auto now = bsp::dwt::timeline_us();
    return servo_ready && target_shovel_pulse_us == shovel_down_us && shovel_down_since &&
           now - servo_started_us >= shovel_startup_us &&
           now - shovel_down_since >= shovel_settle_us;
}
