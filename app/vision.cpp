#include "bsp_usart.hpp"
#include "config.hpp"
#include "memory.hpp"
#include "vision.hpp"
#include "bsp_dwt.hpp"
#include <cmath>
#include "tx_api.h"
#include "usart.h"
static memory::buffer<128> vision_buffer RAM_D1_BSS;

static VisionReceiver vision_receiver;
volatile uint32_t vision_rx_bytes = 0;

static void vision_rx_callback(bsp::usart::handle port, uint8_t* data, uint32_t len)
{
    if (port != bsp::usart::handle::usart6 || data == nullptr)
    {
        return;
    }
    vision_rx_bytes += len;
    vision_receiver.push(data, len, bsp::dwt::timeline_us());
}

pnxtypes::status vision_start()
{
    using pnxtypes::status;

    constexpr auto port = bsp::peripherals::usart6;

    bsp::usart::line_config line{};
    line.baud_rate = 115200;
    line.data_bits = bsp::usart::word_length::bits_8;
    line.stop = bsp::usart::stop_bits::one;
    line.parity_mode = bsp::usart::parity::none;

    auto result = bsp::usart::configure(port.instance, line);
    if (result != status::ok)
    {
        return result;
    }

    result = bsp::usart::init(port, bsp::usart::mode::block);
    if (result != status::ok)
    {
        return result;
    }

    return bsp::usart::start_rx_to_idle(port.instance, vision_buffer,
        bsp::usart::rx_callback::bind<vision_rx_callback>());
}

static float clamp_value(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// 预测兑换框速度
float TargetVelocityEstimator::update(float dy, float chassis_left_velocity, uint32_t image_time_us,
    uint32_t frame_id)
{
    constexpr float MAX_TARGET_SPEED = 0.5f;

    // 原始速度异常判断阈值，调试初值
    constexpr float MAX_RAW_SPEED = 1.2f;

    // 低通滤波时间常数，单位s
    constexpr float FILTER_TAU = 0.06f;

    // 1. 检查输入
    if (!std::isfinite(dy) || !std::isfinite(chassis_left_velocity))
    {
        reset();
        return 0.0f;
    }

    // 2. 第一帧只记录数据
    if (!initialized)
    {
        last_dy = dy;
        last_time_us = image_time_us;
        last_frame_id = frame_id;

        initialized = true;
        valid = false;

        return 0.0f;
    }

    // 3. 没有新视觉帧，保持上一次估计结果
    if (frame_id == last_frame_id)
    {
        return filtered_velocity;
    }

    // 4. 使用同一相机时钟差分，避免把收包抖动计入图像间隔。
    const uint32_t delta_us = image_time_us - last_time_us;

    dt = static_cast<float>(delta_us) * 1e-6f;

    // 5. 时间间隔异常
    if (delta_us < 5000U || delta_us > 100000U)
    {
        reset();
        return 0.0f;
    }

    // 6. 计算视觉相对速度
    relative_velocity = -(dy - last_dy) / dt;

    // 7. 加上底盘自身实际速度
    raw_velocity = chassis_left_velocity + relative_velocity;

    // 8. 更新历史数据
    last_dy = dy;
    last_time_us = image_time_us;
    last_frame_id = frame_id;

    // 9. 检查异常跳变
    if (!std::isfinite(raw_velocity) || std::fabs(raw_velocity) > MAX_RAW_SPEED)
    {
        reset();
        return 0.0f;
    }
    // 10. 自适应滤波
    // 判断是否发生明显反向
    const bool reversing = raw_velocity * filtered_velocity < 0.0f &&
                           std::fabs(raw_velocity) > 0.20f && std::fabs(filtered_velocity) > 0.15f;

    // 正常跟随使用较强滤波
    // 反向时使用较弱滤波
    const float tau = reversing ? 0.010f : FILTER_TAU;

    const float alpha = dt / (tau + dt);

    // 反向时立即消除旧方向的前馈
    if (reversing)
    {
        filtered_velocity = 0.0f;
    }

    filtered_velocity += alpha * (raw_velocity - filtered_velocity);

    filtered_velocity = clamp_value(filtered_velocity, MAX_TARGET_SPEED); // 11. 限制前馈速度

    valid = true;

    return filtered_velocity;
}

// 软死区
static float deadzone(float error, float threshold)
{
    if (error > threshold)
    {
        return error - threshold;
    }

    if (error < -threshold)
    {
        return error + threshold;
    }

    return 0.0f;
}

AutoVelocity calculate_vision_velocity(VisionFrame& frame, VisionControlConfig& config,
    float feedforward_left)
{
    AutoVelocity output{};

    if (!std::isfinite(frame.dx) || !std::isfinite(frame.dy) || !std::isfinite(frame.dyaw))
    {
        return output;
    }

    constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;

    // 角度转弧度
    const float angle = frame.dyaw * DEG_TO_RAD;

    // 计算车尾坐标系下的目标位置误差
    const float error_x = frame.dx - config.distance * std::cos(angle);

    const float error_y = frame.dy - config.distance * std::sin(angle);

    const float error_angle = std::atan2(std::sin(angle), std::cos(angle));

    const float position_error = std::hypot(error_x, error_y);

    // 转换为车身前进、向左的速度
    output.forward = -config.kp_forward * deadzone(error_x, 0.015f);
    const float position_left = -config.kp_left * deadzone(error_y, 0.015f);
    float ff_left = feedforward_left;
    // 位置偏差明显，并且位置修正与前馈方向冲突
    if (position_left * ff_left < 0.0f && std::fabs(error_y) > 0.04f)
    {
        ff_left *= 0.2f;
    }
    output.left = position_left + ff_left;
    output.yaw = config.kp_angle * deadzone(error_angle, 0.015f);

    // 平移速度等比例限幅
    const float speed = std::hypot(output.forward, output.left);

    if (speed > config.max_linear_speed)
    {
        const float scale = config.max_linear_speed / speed;

        output.forward *= scale;
        output.left *= scale;
    }

    // 旋转速度限幅
    output.yaw = clamp_value(output.yaw, config.max_angular_speed);

    // 满足开门条件
    output.arrived = position_error <= config.position_tolerance &&
                     std::fabs(error_angle) <= config.angle_tolerance;

    // 满足持续投放条件
    output.can_unload = position_error <= config.position_tolerance * 1.5f &&
                        std::fabs(error_angle) <= config.angle_tolerance * 1.5f;

    return output;
}

bool vision_read(VisionFrame& output)
{
    const auto previous = tx_interrupt_control(TX_INT_DISABLE);
    output = vision_receiver.latest();
    tx_interrupt_control(previous);

    return output.fresh(bsp::dwt::timeline_us());
}

void vision_send(int command)
{
    static uint64_t last_send_us = 0;

    const uint64_t now = bsp::dwt::timeline_us();

    if (now - last_send_us < 100'000ULL)
    {
        return;
    }

    last_send_us = now;
    VisionCommand packet{};

    packet.header = 0xA5;
    packet.status = command;
    packet.checksum = static_cast<uint8_t>(packet.header + static_cast<uint8_t>(packet.status));

    bsp::usart::transmit(bsp::usart::handle::usart6, reinterpret_cast<const uint8_t*>(&packet),
        sizeof(packet), 1);
}

void TargetVelocityEstimator::reset()
{
    raw_velocity = 0.0f;
    filtered_velocity = 0.0f;
    relative_velocity = 0.0f;

    dt = 0.0f;

    last_dy = 0.0f;
    last_time_us = 0;
    last_frame_id = 0;

    initialized = false;
    valid = false;
}
