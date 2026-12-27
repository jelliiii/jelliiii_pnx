#pragma once

#include "dji_motor.hpp"
#include "m2006.hpp"
#include "heading.hpp"
#include "dji_manager.hpp"
#include "status.hpp"
#include <algorithm>
#include <cmath>

class Chassis
{
public:
    struct chassis_config
    {
        float wheel_radius;
        float a; // 半轮距
        float b; // 半轴距
        float manual_max_wheel_speed; // rad/s
        float vision_max_wheel_speed; // rad/s
        int direction[4] = {-1, 1, 1, -1}; // 实际调的时候可修改 1/-1，
    };

    struct ChassisFeedback
    {
        float vx = 0.0f; // 横向实际速度 m/s
        float vy = 0.0f; // 纵向实际速度 m/s
        float wz = 0.0f; // 实际角速度 rad/s

        bool valid = false;
    };

    ChassisFeedback feedback{};

    motor::dji::manager chassis_motor_manager;
    motor::dji::m2006 motors[4]; // motor.cmd.velocity = direction[i] * wheel_target[i];

private:
    const chassis_config& config;
    float wheel_limit = 0.0f;
    float vx = 0.0f; // m/s
    float vy = 0.0f; // m/s
    float wz = 0.0f; // rad/s

    bool stop_pending = false;
    uint32_t stop_since_us = 0;

    void solve_wheel_speed(float yaw_correction, bool exchange, float command_scale); // 解算各电机速度并写入各个电机的 cmd

    void forward_kinematics();

public:
    explicit Chassis(chassis_config& cfg) : config(cfg) {}

    // 每个控制周期只读取一次，退让分配和四轮解算共用本周期上限。
    void select_wheel_limit(bool vision_mode)
    {
        const float limit = vision_mode ? config.vision_max_wheel_speed : config.manual_max_wheel_speed;
        wheel_limit = std::isfinite(limit) && limit > 0.0f ? limit : 0.0f;
    }

    float wheel_linear_limit() const
    {
        return config.wheel_radius * wheel_limit;
    }
    void set_chassis_vel(float _vx, float _vy, float _wz); // 设置底盘速度并限速
    void stop();
    void update(uint32_t now_us, bool exchange, float yaw_limit, bool imu_enabled);
    bool all_online();
};

inline void Chassis::set_chassis_vel(float _vx, float _vy, float _wz)
{
    vx = _vx;
    vy = _vy;
    wz = _wz;
}

inline bool Chassis::all_online()
{
    bool all_online = true;
    for (auto& m : motors)
    {
        if (m.motor_state != motor::state::online)
        {
            all_online = false;
            break;
        }
    }
    return all_online;
}

inline void Chassis::solve_wheel_speed(float yaw_correction, bool exchange, float command_scale)
{ // 考虑限幅
    const float arm = config.a + config.b;
    const float inverse_radius = 1.0f / config.wheel_radius;
    float lateral = vx;
    float forward = vy;
    float rotate = (wz + yaw_correction) * arm;
    if (exchange)
    {
        // 先复现原有限幅，再为 IMU 让出横移余量，不放大靠近速度或削弱退让。
        const float limit = wheel_linear_limit();
        forward *= command_scale;
        const float room = std::fmax(0.0f, limit - std::fabs(forward));
        rotate = std::clamp((wz * command_scale + yaw_correction) * arm, -room, room);
        lateral = std::copysign(std::fmin(std::fabs(vx * command_scale), room - std::fabs(rotate)), vx);
    }
    float wheel_speed[4]{(forward - lateral + rotate) * inverse_radius,
        (forward + lateral - rotate) * inverse_radius, (forward - lateral - rotate) * inverse_radius,
        (forward + lateral + rotate) * inverse_radius};

    // 四轮同比例限幅，保持运动比例。
    float peak = 0.0f;

    for (float speed : wheel_speed)
    {
        const float magnitude = std::fabs(speed);

        if (magnitude > peak)
        {
            peak = magnitude;
        }
    }

    float scale = 1.0f;

    if (peak > wheel_limit)
    {
        scale = wheel_limit / peak;
    }

    for (uint8_t i = 0; i < 4; ++i)
    {
        motors[i].cmd.velocity = static_cast<float>(config.direction[i]) * wheel_speed[i] * scale;
    }
}

inline void Chassis::forward_kinematics()
{
    // 1. 检查四个电机是否在线
    if (!all_online())
    {
        feedback = {};
        return;
    }

    // 2. 获取四个轮子的真实角速度
    float w[4]{};

    for (uint8_t i = 0; i < 4; ++i)
    {
        // 还原电机安装方向
        w[i] = motors[i].fdb.velocity * static_cast<float>(config.direction[i]);

        // 防止异常反馈参与运算
        if (!std::isfinite(w[i]))
        {
            feedback = {};
            return;
        }
    }

    // 3. 获取底盘物理参数
    const float R = config.wheel_radius;
    const float L = config.a + config.b;

    if (!(R > 0.0f) || !(L > 0.0f))
    {
        feedback = {};
        return;
    }

    // 4. 麦轮正运动学

    // 横向速度
    feedback.vx = R * 0.25f * (-w[0] + w[1] - w[2] + w[3]);

    // 纵向速度
    feedback.vy = R * 0.25f * (w[0] + w[1] + w[2] + w[3]);

    // 底盘旋转角速度
    feedback.wz = R / (4.0f * L) * (w[0] - w[1] - w[2] + w[3]);

    feedback.valid = true;
}

inline void Chassis::update(uint32_t now_us, bool exchange, float yaw_limit, bool imu_enabled)
{
    // 1. 读取四轮最新反馈
    for (auto& m : motors)
    {
        chassis_motor_manager.update_feedback(m);
    }
    //  2. 根据四轮反馈计算底盘实际速度
    forward_kinematics();
    float scale = 1.0f;
    if (exchange)
    {
        const float peak = std::fabs(vx) + std::fabs(vy) + std::fabs(wz * (config.a + config.b));
        if (peak > wheel_linear_limit())
        {
            scale = wheel_linear_limit() / peak;
        }
    }
    const float yaw_correction =
        heading::update(vx, vy, wz * scale, feedback.valid, exchange, yaw_limit, imu_enabled);
    // 3. 解算、限幅，把目标写入各电机cmd(先判断是否在线)
    if (all_online())
    {
        solve_wheel_speed(yaw_correction, exchange, scale);

        // 整车零指令且四轮连续静止后清积分，保留减速制动和换向时的控制。
        constexpr float stop_speed = 0.3f; // rad/s
        constexpr uint32_t stop_hold_us = 50'000U;
        bool stopped = feedback.valid;
        for (const auto& m : motors)
        {
            stopped = stopped && m.cmd.velocity == 0.0f && std::fabs(m.fdb.velocity) < stop_speed;
        }
        if (stopped && !stop_pending)
        {
            stop_since_us = now_us;
        }
        stop_pending = stopped;
        const bool clear_integral = stopped && now_us - stop_since_us >= stop_hold_us;

        for (auto& m : motors)
        {
            if (clear_integral)
            {
                m.speed_pid.i_out = 0.0f;
            }
            m.motor_mode = motor::mode::vel;
        }
    }
    else
    {
        stop_pending = false;
        for (auto& m : motors)
        {
            m.speed_pid.clear();
            m.cmd.velocity = 0.0f;
            m.motor_mode = motor::mode::relax;
        }
    }
    // 4. 更新电机控制输出
    chassis_motor_manager.update();

    // 5. 按发送调度发送电流指令
    chassis_motor_manager.transmit(now_us);
}

inline void Chassis::stop()
{
    stop_pending = false;
    vx = 0.0f;
    vy = 0.0f;
    wz = 0.0f;

    for (auto& m : motors)
    {
        m.cmd.velocity = 0.0f;
        m.speed_pid.clear();
        m.motor_mode = motor::mode::relax;
    }
}
