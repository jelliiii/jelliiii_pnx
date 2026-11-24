#include "bsp_usart.hpp"
#include "config.hpp"
#include "memory.hpp"
#include "vision.hpp"
#include "bsp_dwt.hpp"
#include <cmath>

static memory::buffer<128> vision_buffer RAM_D1_BSS;

VisionFrame vision_data{};
uint32_t last_vision_rx_us = 0; // 记录最后一次收到视觉数据的时间
bool vision_online = false;

// 由你的视觉协议解析模块实现：
// 必须在返回前复制数据；不能保存 data 指针供之后使用。
// 在中断中调用，不能阻塞。
void vision_push_bytes_from_isr(const uint8_t* data, uint32_t len)
{
    // 简单状态机查找帧头 (实际工程建议用环形缓冲区遍历)
    if (len < sizeof(VisionFrame))
    {
        return;
    }

    if (data[0] == 0xA5)
    {
        // 1. 拷贝数据
        VisionFrame temp_frame;
        memcpy(&temp_frame, data, sizeof(VisionFrame));

        // 2. 校验和验证 (假设是除了校验位外，前面所有字节的和)
        uint8_t sum = 0;
        for (size_t i = 0; i < sizeof(VisionFrame) - 1; ++i)
        {
            sum += data[i];
        }
        if (sum == temp_frame.checksum)
        {
            // 校验通过，更新全局数据
            vision_data = temp_frame;
            last_vision_rx_us = bsp::dwt::timeline_us(); // 记录接收时间
            vision_online = true;
        }
    }
};

static void vision_rx_callback(bsp::usart::handle port, uint8_t* data, uint32_t len)
{
    if (port != bsp::usart::handle::usart2 || data == nullptr)
    {
        return;
    }

    vision_push_bytes_from_isr(data, len);
}

pnxtypes::status vision_start()
{
    using pnxtypes::status;

    constexpr auto port = bsp::peripherals::usart2;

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

struct VisionPose
{
    float x;     // m，前方为正
    float y;     // m，左方为正
    float theta; // rad，标志物向内法线，逆时针为正
};

struct AutoVelocity
{
    float forward; // m/s
    float left;    // m/s
    float yaw;     // rad/s，逆时针为正
    bool arrived;
};

struct VisionControlConfig
{
    float distance = 0.30f;

    float kp_position = 0.8f;
    float kp_angle = 1.5f;

    float max_linear_speed = 0.20f;
    float max_angular_speed = 0.50f;

    float position_tolerance = 0.015f;
    float angle_tolerance = 0.03f;
};

static float clamp_value(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

AutoVelocity calculate_vision_velocity(const VisionPose& pose, const VisionControlConfig& config,
    bool automatic_enabled, bool vision_fresh)
{
    AutoVelocity output{};

    if (!automatic_enabled || !vision_fresh || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.theta))
    {
        return output;
    }

    const float error_x = pose.x - config.distance * std::cos(pose.theta);

    const float error_y = pose.y - config.distance * std::sin(pose.theta);

    const float error_angle = std::atan2(std::sin(pose.theta), std::cos(pose.theta));

    const float position_error = std::hypot(error_x, error_y);

    const bool position_ok = position_error <= config.position_tolerance;

    const bool angle_ok = std::fabs(error_angle) <= config.angle_tolerance;

    output.arrived = position_ok && angle_ok;

    if (!position_ok)
    {
        output.forward = config.kp_position * error_x;
        output.left = config.kp_position * error_y;

        // 限制合成平移速度，保持移动方向。
        const float speed = std::hypot(output.forward, output.left);

        if (speed > config.max_linear_speed)
        {
            const float scale = config.max_linear_speed / speed;
            output.forward *= scale;
            output.left *= scale;
        }
    }

    if (!angle_ok)
    {
        output.yaw = clamp_value(config.kp_angle * error_angle, config.max_angular_speed);
    }

    return output;
}