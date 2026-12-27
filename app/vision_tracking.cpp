#include "vision.hpp"

// 手动校准曝光到收包的延迟（毫秒）。正值把曝光时刻往前推，负值往后移。
constexpr int32_t VISION_DELAY_OFFSET_MS = 1;

static uint64_t capture_delay_us(const VisionFrame& frame)
{
    const int64_t measured = static_cast<int64_t>(frame.total_age_us(frame.received_us));
    const int64_t adjusted = measured + VISION_DELAY_OFFSET_MS * 1000LL;
    return adjusted > 0 ? static_cast<uint64_t>(adjusted) : 0ULL;
}

constexpr float NORMAL_TAU = 0.060f;
constexpr float START_TAU = 0.020f;
constexpr float STOP_TAU = 0.010f;
constexpr float REVERSE_TAU = 0.010f;
constexpr uint8_t FAST_FILTER_FRAMES = 5;

static float clamp_value(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// 接收兑换框或退出码的有效位姿帧。首次/失锁后用两帧确认，孤立异常不移动基准。
bool PositionFilter::update(const VisionFrame& f, const VelocityHistory& history)
{
    if (sequence && sequence == f.sequence)
    {
        return accepted;
    }
    sequence = f.sequence;
    accepted = false;
    history_missing = false;
    if (!f.sequence || (f.status != 1 && f.status != 3) || !(f.dx > 0) || !std::isfinite(f.dx) ||
        !std::isfinite(f.dy) || !std::isfinite(f.dyaw))
    {
        ++rejects;
        return false;
    }
    const uint32_t dt_us = f.image_time_us - reference.image_time_us;
    const auto delay = capture_delay_us(f);
    float left = 0, forward = 0;
    if (!reference.sequence || reference.generation != f.generation || dt_us > 100000U ||
        f.received_us < delay + dt_us)
    {
        locked = false;
        reference = f;
        return false;
    }
    if (dt_us < 5000U)
    {
        return false;
    }
    const auto end = f.received_us - delay;
    if (!history.displacement(end - dt_us, end, left) ||
        !history.forward_displacement(end - dt_us, end, forward))
    {
        history_missing = true;
        locked = false;
        reference = f;
        return false;
    }
    // 车尾相机：底盘向前走，dx 增大；底盘向左走，dy 增大。
    const float dx = f.dx - reference.dx - forward;
    const float dy = f.dy - reference.dy - left;
    residual_m = std::hypot(dx, dy);
    const float dt = dt_us * 1e-6f;
    limit_m = MAX_TARGET_SPEED * dt + noise_m;
    if (residual_m > limit_m || std::fabs(dy / dt) > MAX_RAW_SPEED)
    {
        ++rejects;
        if (!locked)
        {
            reference = f;
        }
        return false;
    }
    reference = f;
    locked = accepted = true;
    return true;
}

// 预测兑换框速度
float TargetVelocityEstimator::update(const VisionFrame& frame, const VelocityHistory& history)
{
    const float dy = frame.dy;
    const uint32_t frame_id = frame.sequence;
    const uint32_t image_time_us = frame.image_time_us;


    // 1. 检查输入
    if (!std::isfinite(dy) || (frame.status != 1 && frame.status != 3) || !frame.sequence)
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

    // 4. 计算视觉帧之间的时间差
    uint32_t delta_us = image_time_us - last_time_us;

    dt = static_cast<float>(delta_us) * 1e-6f;

    // 5. 时间间隔异常
    // 时间间隔过短，暂时不进行差分
    if (delta_us < 5000U)
    {
        return filtered_velocity;
    }

    // 时间间隔过长，历史数据失去参考意义
    // PTS 仅做差，曝光时刻通过本地收包时间和相机帧龄回推。
    const auto delay = capture_delay_us(frame);
    const auto capture = frame.received_us - delay;
    float distance = 0;
    if (delta_us > 100000U || frame.received_us < delay + delta_us ||
        !history.displacement(capture - delta_us, capture, distance))
    {
        reset();

        last_dy = dy;
        last_time_us = image_time_us;
        last_frame_id = frame_id;
        initialized = true;

        return 0.0f;
    }
    // 6. 计算视觉相对速度
    relative_velocity = -(dy - last_dy) / dt;

    // 7. 加上底盘自身实际速度
    aligned_left_velocity = distance / dt;
    raw_velocity = aligned_left_velocity + relative_velocity;

    // 8. 更新历史数据
    last_dy = dy;
    last_time_us = image_time_us;
    last_frame_id = frame_id;

    // 9. 检查异常跳变
    // 非法浮点数
    if (!std::isfinite(raw_velocity))
    {
        reset();
        return 0.0f;
    }

    // 原始速度异常
    if (std::fabs(raw_velocity) > MAX_RAW_SPEED)
    {
        ++abnormal_count;

        // 连续三帧异常
        if (abnormal_count >= 3)
        {
            reset();
            return 0.0f;
        }

        // 单帧异常，降低旧速度的影响
        filtered_velocity *= 0.5f;

        valid = false;

        return filtered_velocity;
    }

    // 恢复正常
    abnormal_count = 0;
    // 10. 自适应滤波
    // 突然反向
    const bool reversing = raw_velocity * filtered_velocity < 0.0f &&
                           std::fabs(raw_velocity) > 0.20f && std::fabs(filtered_velocity) > 0.15f;

    // 突然起步
    const bool starting = std::fabs(filtered_velocity) < 0.10f && std::fabs(raw_velocity) > 0.25f;

    // 突然停止
    const bool stopping = std::fabs(filtered_velocity) > 0.25f && std::fabs(raw_velocity) < 0.10f;

    // 根据运动状态启动快速滤波
    suppress_prediction = reversing || stopping;
    if (reversing)
    {
        filtered_velocity = 0.0f;

        fast_filter_tau = REVERSE_TAU;
        fast_filter_count = FAST_FILTER_FRAMES;
    }
    else if (stopping)
    {
        fast_filter_tau = STOP_TAU;
        fast_filter_count = FAST_FILTER_FRAMES;
    }
    else if (starting)
    {
        fast_filter_tau = START_TAU;
        fast_filter_count = FAST_FILTER_FRAMES;
    }

    // 默认使用正常滤波
    float tau = NORMAL_TAU;

    // 快速滤波保持
    if (fast_filter_count > 0)
    {
        tau = fast_filter_tau;

        --fast_filter_count;
    }

    // 一阶低通滤波
    const float alpha = dt / (tau + dt);

    filtered_velocity += alpha * (raw_velocity - filtered_velocity);

    // 限幅
    filtered_velocity = clamp_value(filtered_velocity, MAX_TARGET_SPEED);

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

// 两个视觉任务共用转向算法，各自配置死区。输入为归一化后的弧度。
static float vision_yaw(float error, const VisionControlConfig& config)
{
    const float correction = config.kp_angle * deadzone(error, config.yaw_deadzone_rad);
    return clamp_value(correction, config.max_angular_speed);
}

AutoVelocity calculate_vision_velocity(VisionFrame& frame, VisionControlConfig& config,
    float feedforward_left, float correction_left)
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
    // 与后门距离判断一致，保持相机纵向距离，不随 yaw 缩短。
    const float error_x = frame.dx - config.distance;

    const float error_y = frame.dy - (config.project_yaw ? config.distance * std::sin(angle) : 0.0f);

    const float error_angle = std::atan2(std::sin(angle), std::cos(angle));

    const float position_error = std::hypot(error_x, error_y);

    // 转换为车身前进、向左的速度
    const float kp = error_x < 0.0f ? config.kp_retreat : config.kp_forward;
    output.forward = -kp * deadzone(error_x, config.forward_deadzone_m);
    // 增益连续变化
    // 只修正横向控制误差，开门、到位和纵向保护使用原始观测。
    const float control_error_y = error_y - correction_left;
    const float abs_error_y = std::fabs(control_error_y);

    constexpr float SMALL_ERROR = 0.02f;
    constexpr float LARGE_ERROR = 0.08f;
    constexpr float MAX_KP_LEFT = 16.0f;

    // 增益插值比例
    float ratio = (abs_error_y - SMALL_ERROR) / (LARGE_ERROR - SMALL_ERROR);

    // 限制在 0～1
    if (ratio < 0.0f)
    {
        ratio = 0.0f;
    }
    else if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }

    // 动态横向增益
    const float dynamic_kp_left = config.kp_left + ratio * (MAX_KP_LEFT - config.kp_left);

    // 位置环修正速度
    const float position_left = -dynamic_kp_left * deadzone(control_error_y, config.left_deadzone_m);
    float ff_left = feedforward_left;
    // 位置偏差明显，并且位置修正与前馈方向冲突
    if (position_left * ff_left < 0.0f)
    {
        float ratio = (abs_error_y - 0.02f) / 0.04f;

        ratio = std::fmax(0.0f, std::fmin(ratio, 1.0f));

        ff_left *= 1.0f - 0.8f * ratio;
    }
    output.left = position_left + ff_left;
    output.yaw = vision_yaw(error_angle, config);

    // 前馈和位置修正叠加后，各轴独立限幅。
    output.forward = clamp_value(output.forward, config.max_forward_speed);
    output.left = clamp_value(output.left, config.max_left_speed);


    // 满足开门条件
    output.arrived = position_error <= config.position_tolerance &&
                     std::fabs(error_angle) <= config.angle_tolerance;

    // 满足持续投放条件
    output.can_unload = position_error <= config.position_tolerance * 1.5f &&
                        std::fabs(error_angle) <= config.angle_tolerance * 1.5f;

    return output;
}

// 车尾朝框，正纵向速度是远离。轮缘峰值为 |vx| + |vy| + L|wz|。
void reserve_retreat_speed(AutoVelocity& v, float wheel_limit_mps, float arm_m)
{
    if (v.forward <= 0.0f)
    {
        return;
    }
    v.forward = std::fmin(v.forward, wheel_limit_mps);
    const float remaining = wheel_limit_mps - v.forward;
    const float required = std::fabs(v.left) + arm_m * std::fabs(v.yaw);
    if (required > remaining)
    {
        const float scale = remaining / required;
        v.left *= scale;
        v.yaw *= scale;
    }
}

void TargetVelocityEstimator::reset()
{
    *this = TargetVelocityEstimator{};
}

void TargetVelocityEstimator::predict(const VisionFrame& frame, const VelocityHistory& history,
    uint64_t now, float yaw_rate)
{
    constexpr float gain = 0.5f;
    constexpr float limit = 0.025f;
    prediction_used = false;
    predicted_dy = frame.dy;
    target_shift = chassis_shift = correction_left = 0;
    // 只校准收包前的延迟，保留板上实际等待时间及原始帧龄保护。
    if (!frame.fresh(now))
    {
        return;
    }
    const auto age = capture_delay_us(frame) + (now - frame.received_us);
    constexpr uint32_t fade_start_us = 80000U;
    constexpr uint32_t fade_end_us = 120000U;
    if (!valid || suppress_prediction || (frame.status != 1 && frame.status != 3) || frame.sequence != last_frame_id ||
        !std::isfinite(yaw_rate) || std::fabs(yaw_rate) >= 0.3f || age >= fade_end_us || age > now ||
        !history.displacement(now - age, now, chassis_shift))
    {
        return;
    }

    // 曝光到现在的目标位移减去自身位移。相机 dy 和车体左向符号相反。
    target_shift = filtered_velocity * (float(age) * 1e-6f);
    const float relative_shift = target_shift - chassis_shift;
    // 起步时滤波速度尚未跟上，避免补偿方向与最新相对运动相反。
    if (relative_shift * relative_velocity < 0.0f)
    {
        return;
    }
    // 对限幅后的补偿衰减，避免满幅时在截止点骤降。转速接近阈值时同样淡出。
    const float age_weight = age <= fade_start_us ? 1.0f :
        float(fade_end_us - age) / float(fade_end_us - fade_start_us);
    const float yaw_weight = std::fmin(1.0f, (0.3f - std::fabs(yaw_rate)) / 0.1f);
    correction_left = clamp_value(gain * relative_shift, limit) * age_weight * yaw_weight;
    predicted_dy = frame.dy - correction_left;
    prediction_used = true;
}
