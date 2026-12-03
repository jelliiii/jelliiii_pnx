#include "bsp_pwm.hpp"
#include "m2006.hpp"
#include "chassis.hpp"
#include "dji_motor.hpp"

using pnxtypes::status;

motor::dji::m2006 roller_motor;
motor::dji::config_t motor_config{36.0f, 1000, 1000.0f, 100.0f, 8192}; // 初始化配置可随时修改

extern Chassis chassis;

namespace
{
constexpr auto servo_timer = bsp::peripherals::tim1;

constexpr auto shovel_channel = bsp::pwm::channel::ch1;
constexpr auto gate_channel = bsp::pwm::channel::ch2;
// 按舵机规格及机械限位修改。
constexpr uint32_t min_pulse_us = 1000;
constexpr uint32_t max_pulse_us = 2000;
constexpr uint32_t initial_pulse_us = 1500;

constexpr uint32_t gate_closed_us = 1200;
constexpr uint32_t gate_open_us = 1800;

constexpr uint32_t shovel_down_us = 1200;
constexpr uint32_t shovel_dump_us = 1800;

} // namespace

pnxtypes::status collector_init(bsp::can::handle bus)
{
    //  两个舵机共用 TIM1 的 20 ms 周期。
    auto result = bsp::pwm::set_period_us(servo_timer, 20000);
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

    return result;
}

void shovel_set_dump(bool dump)
{
    bsp::pwm::set_pulse_width_us(servo_timer, shovel_channel,
        dump ? shovel_dump_us : shovel_down_us);
}

void rear_gate_set_open(bool open)
{
    bsp::pwm::set_pulse_width_us(servo_timer, gate_channel, open ? gate_open_us : gate_closed_us);
}
