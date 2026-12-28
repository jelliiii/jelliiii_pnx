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
// 与原匀速轨迹相比的位移差。超过两帧噪声余量才允许单帧快速反向。
constexpr float REVERSE_EVIDENCE_M = 0.015f;
constexpr float REVERSE_TRAVEL_M = 0.008f; // 单帧内框本身沿新方向至少走 8 mm
constexpr float REVERSE_MAX_SPEED = MAX_TARGET_SPEED + 0.30f;

static float clamp_value(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// 首次锁定和重建都要用两张不同的图。候选帧不能单独控制底盘或开门。
bool PositionFilter::update(const VisionFrame& f, const VelocityHistory& history, bool uniform)
{
    if (sequence && sequence == f.sequence)
    {
        return accepted;
    }
    sequence = f.sequence;
    accepted = false;
    history_missing = false;
    if (!f.sequence || (f.status != 1 && f.status != 3) || !(f.dx > 0) || !std::isfinite(f.dx) ||
        !std::isfinite(f.dy) || !std::isfinite(f.dyaw) || !f.fresh(f.received_us))
    {
        candidate = {};
        ++rejects;
        return false;
    }

    const auto delay = capture_delay_us(f);
    const auto comparable = [&](const VisionFrame& base)
    {
        const uint32_t dt_us = f.image_time_us - base.image_time_us;
        return base.sequence && base.generation == f.generation && base.status == f.status &&
               dt_us <= 100000U && f.received_us >= delay + dt_us;
    };
    const auto matches = [&](const VisionFrame& base, float tolerance)
    {
        const uint32_t dt_us = f.image_time_us - base.image_time_us;
        const auto end = f.received_us - delay;
        float left = 0, forward = 0;
        if (!history.displacement(end - dt_us, end, left) ||
            !history.forward_displacement(end - dt_us, end, forward))
        {
            history_missing = true;
            return false;
        }
        // 车尾相机：底盘向前走，dx 增大；底盘向左走，dy 增大。
        const float dx = f.dx - base.dx - forward;
        const float dy = f.dy - base.dy - left;
        const float dt = dt_us * 1e-6f;
        residual_m = std::hypot(dx, dy);
        limit_m = MAX_TARGET_SPEED * dt + tolerance;
        // 小球高速采帧时 10 ms 内 7 mm 的误差就能让逐帧速度越限。
        // 保持相同的二维位移上限，交给平滑框速判断匀速，避免将毫米级噪声当成丢码。
        return residual_m <= limit_m &&
               ((uniform && f.status == 1) || std::fabs(dy / dt) <= MAX_RAW_SPEED);
    };

    // 优先跨过孤立坏帧。旧基准不符时，仅兑换框可用连续两张新图重建。
    const bool same_track = comparable(reference);
    if (same_track && f.image_time_us - reference.image_time_us < 5000U)
    {
        candidate = {};
        return false;
    }
    // 连续拒绝后不再让旧基准的时间窗口越变越宽，必须由相邻新图互证。
    const bool isolated = !candidate.sequence || candidate.sequence == reference.sequence + 1U;
    if (same_track && isolated && matches(reference, noise_m))
    {
        pair_start = reference;
    }
    else if (f.status == 1 && f.sequence == candidate.sequence + 1U && comparable(candidate) &&
             f.image_time_us - candidate.image_time_us >= 5000U && matches(candidate, 1e-6f))
    {
        // 脱离旧基准时要求补偿后的位移符合框速上限，仅保留浮点舍入余量。
        pair_start = candidate;
        history_missing = false;
    }
    else
    {
        candidate = {};
        if (same_track && !history_missing)
        {
            ++rejects;
            if (locked)
            {
                if (f.status == 1)
                {
                    candidate = f;
                }
                return false;
            }
        }
        locked = false;
        reference = f;
        return false;
    }
    candidate = {};
    reference = f;
    locked = accepted = true;
    return true;
}

// 丢码打断连续确认。停车或进入短追后丢弃旧速度，保留限时的方向记录。
void BallTracking::interrupt(bool discard_speed)
{
    if (discard_speed)
    {
        speed = 0.0f;
    }
    candidate = 0;
    steady = false;
    travel_m = 0.0f;
    checking_still = stationary = false;
}

// 重识别不能推迟本程关门时间，只有再次确认换向才开始下一程。
bool BallTracking::return_window(uint64_t now, uint32_t travel_us, uint32_t lead_us) const
{
    return turned && now >= turn_us && travel_us > lead_us && now - turn_us < travel_us - lead_us;
}

bool BallTracking::can_feed(uint64_t now, uint32_t travel_us, uint32_t lead_us) const
{
    if (stationary)
    {
        return direction == 0;
    }
    return steady && return_window(now, travel_us, lead_us);
}

// 已确认过的返程同向恢复时，可同步重新确认居中。匀速确认完成前仍禁止开门。
bool BallTracking::rechecking_return(uint64_t now, uint32_t travel_us, uint32_t lead_us) const
{
    return !steady && !stationary && candidate == direction &&
           std::fabs(direction * speed - speed_mps) <= speed_tolerance &&
           return_window(now, travel_us, lead_us);
}

// raw 已扣除曝光期间的底盘位移。仅在新的、互证通过的图像上调用。
float BallTracking::update(const VisionFrame& frame, float raw, float dt)
{
    // 跨丢码不沿用速度。方向只按最后一次确认匀速的曝光时间保留，坏帧不能续期。
    if (frame.received_us - last_received_us >= VisionFrame::max_frame_age_us)
    {
        interrupt(true);
    }
    last_received_us = frame.received_us;
    const uint64_t capture = frame.received_us - capture_delay_us(frame);
    if (direction && frame.received_us - last_steady_us >= direction_hold_us)
    {
        direction = 0;
        turned = false;
        turn_us = last_steady_us = 0;
    }
    const uint32_t now = frame.image_time_us;
    speed += dt / (NORMAL_TAU + dt) * (raw - speed);
    // 反向位移超过测距误差时立即跟车，开门仍等返程确认。
    if (steady && direction * raw * dt < -PositionFilter::noise_m)
    {
        speed = clamp_value(raw, speed_mps);
    }

    // 平滑速度识别停顿和换向，整段净位移确认方向，允许单帧偏离匀速。
    const int8_t sign = speed > 0.0f ? 1 : -1;
    const bool moving = std::fabs(std::fabs(speed) - speed_mps) <= hold_tolerance;
    if (steady && (!moving || direction != sign))
    {
        interrupt();
    }

    // 同速跟车时 dy 也几乎不变。用轮速补偿后的净位移排除跟车和端点短暂停顿。
    if (std::fabs(speed) > still_speed_mps)
    {
        checking_still = stationary = false;
    }
    else if (!checking_still)
    {
        checking_still = true;
        still_since_us = now;
        still_offset_m = 0.0f;
    }
    else
    {
        still_offset_m += raw * dt;
        if (std::fabs(still_offset_m) > PositionFilter::noise_m)
        {
            checking_still = stationary = false;
        }
        else if (uint32_t(now - still_since_us) >= still_confirm_us)
        {
            stationary = true;
            still_since_us = now;
            still_offset_m = 0.0f;
            candidate = 0;
        }
    }
    if (stationary)
    {
        return 0.0f;
    }

    if (!steady && candidate != sign)
    {
        candidate = sign;
        since_us = now;
        travel_m = 0.0f;
    }
    else if (!steady)
    {
        // 累加带符号的框位移，相邻帧中的同一测距误差会抵消。
        travel_m += raw * dt;
        const uint32_t elapsed = now - since_us;
        if (elapsed >= confirm_us)
        {
            const float mean = candidate * travel_m / (elapsed * 1e-6f);
            if (std::fabs(mean - speed_mps) <= speed_tolerance && moving)
            {
                // 必须看到两段反向运动，允许跨过零速或在端点短暂停留。
                if (direction && direction != candidate)
                {
                    // 跨长间断不能推断新端点。同向恢复只能沿用原来的关门时限。
                    turn_us = last_steady_us;
                    turned = turn_us != 0;
                }
                direction = candidate;
                steady = true;
            }
            since_us = now;
            travel_m = 0.0f;
        }
    }

    if (steady)
    {
        last_steady_us = capture;
    }
    // 等待开门不妨碍转向跟随。稳定后用比赛给定速度，消除帧差噪声。
    return steady ? direction * speed_mps : clamp_value(speed, speed_mps);
}

// 严格使用位置过滤通过的同一对图像。拒帧后不把失效的速度带给新基准。
float TargetVelocityEstimator::update(const PositionFilter& filter, const VelocityHistory& history,
    BallTracking* ball)
{
    if (!filter.accepted)
    {
        if (ball)
        {
            ball->interrupt();
        }
        if (initialized)
        {
            reset();
        }
        return 0.0f;
    }
    if (last_frame_id != filter.reference.sequence && last_frame_id != filter.pair_start.sequence)
    {
        reset();
        update(filter.pair_start, history);
    }
    return update(filter.reference, history, ball);
}

// 预测兑换框速度
float TargetVelocityEstimator::update(const VisionFrame& frame, const VelocityHistory& history,
    BallTracking* ball)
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
    const float previous_raw = raw_velocity;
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
    const bool abnormal = ball
        ? std::fabs(raw_velocity) * dt > MAX_TARGET_SPEED * dt + PositionFilter::noise_m
        : std::fabs(raw_velocity) > MAX_RAW_SPEED;
    if (abnormal)
    {
        reversal_pending = false;
        stop_pending = false;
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
    if (ball)
    {
        // 小球不走随机框的快慢滤波切换、单帧急停和换向等待。
        filtered_velocity = ball->update(frame, raw_velocity, dt);
        gate_speed = ball->stationary ? 0.0f : ball->speed;
        turn_risk = !ball->steady && !ball->stationary;
        suppress_prediction = turn_risk;
        reversal_pending = false;
        valid = true;
        return filtered_velocity;
    }

    // 10. 自适应滤波
    // 反向既要看地面坐标下的框速，也要看偏离原轨迹的位移，避免短帧差分放大噪声。
    const bool opposite =
        raw_velocity * filtered_velocity < 0.0f && std::fabs(raw_velocity) > 0.10f;
    // 两侧任一段明显超速也视为存疑，避免一次测距跳动及其回弹连触发两次反向。
    const bool strong = std::fabs(raw_velocity) > 0.20f &&
                        std::fabs(raw_velocity) <= REVERSE_MAX_SPEED &&
                        std::fabs(previous_raw) <= REVERSE_MAX_SPEED &&
                        std::fabs(raw_velocity) * dt >= REVERSE_TRAVEL_M &&
                        std::fabs(raw_velocity - filtered_velocity) * dt >= REVERSE_EVIDENCE_M;
    const bool suspect = opposite && (std::fabs(filtered_velocity) > 0.15f || reversal_pending);
    const bool reversing = suspect && (strong || reversal_pending);
    reversal_pending = suspect && !reversing;

    // 急停首帧先按普通滤波减速，连续两张新图近零再使用快速滤波。
    const bool stopping =
        std::fabs(raw_velocity) <= 0.10f && (std::fabs(filtered_velocity) > 0.25f || stop_pending);
    const bool confirmed_stop = stopping && stop_pending;
    stop_pending = stopping && !confirmed_stop;
    const bool starting = std::fabs(filtered_velocity) < 0.10f && std::fabs(raw_velocity) > 0.25f;
    suppress_prediction = suspect || stopping;
    // 快速滤波会放大单帧测距噪声。后门复用原始框速，按常规时间常数平滑。
    const float prior_speed = std::fabs(gate_speed);
    const float drop = prior_speed - std::copysign(1.0f, gate_speed) * raw_velocity;
    const bool slowing = prior_speed >= 0.25f && drop > 0.10f;
    // 急停、反向允许一帧触发，一般减速至少两帧。用位移差过滤高帧率测距抖动。
    const bool confirm = suppress_prediction || slowing_m > 0.0f;
    slowing_m = slowing ? slowing_m + drop * dt : 0.0f;
    turn_risk = suspect || (confirm && slowing_m >= 0.0075f);
    gate_speed += dt / (NORMAL_TAU + dt) * (raw_velocity - gate_speed);

    if (reversal_pending || stop_pending)
    {
        // 存疑时先减速，不能让残留的快速滤波把一次跳变放大为反向。
        fast_filter_count = 0;
    }
    else if (reversing)
    {
        filtered_velocity = 0.0f;

        fast_filter_tau = REVERSE_TAU;
        fast_filter_count = FAST_FILTER_FRAMES;
    }
    else if (confirmed_stop)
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

    const float measured = (reversal_pending || stopping) ? 0.0f : raw_velocity;
    filtered_velocity += alpha * (measured - filtered_velocity);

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

static float adaptive_left(float error_y, const VisionControlConfig& config,
    float feedforward_left, float correction_left)
{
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
    const float position_left =
        -dynamic_kp_left * deadzone(control_error_y, config.left_deadzone_m);
    float ff_left = feedforward_left;
    // 位置偏差明显，并且位置修正与前馈方向冲突
    if (position_left * ff_left < 0.0f)
    {
        float ratio = (abs_error_y - 0.02f) / 0.04f;

        ratio = std::fmax(0.0f, std::fmin(ratio, 1.0f));

        ff_left *= 1.0f - 0.8f * ratio;
    }
    return position_left + ff_left;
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

    const float error_y =
        frame.dy - (config.project_yaw ? config.distance * std::sin(angle) : 0.0f);

    const float error_angle = std::atan2(std::sin(angle), std::cos(angle));

    const float position_error = std::hypot(error_x, error_y);

    // 转换为车身前进、向左的速度
    const float kp = error_x < 0.0f ? config.kp_retreat : config.kp_forward;
    output.forward = -kp * deadzone(error_x, config.forward_deadzone_m);
    output.yaw = vision_yaw(error_angle, config);
    if (config.uniform)
    {
        // 匀速段只叠加固定比例的位置修正，避免位置误差同时改变增益和前馈。
        output.left = feedforward_left - config.kp_left * deadzone(error_y, config.left_deadzone_m);
    }
    else
    {
        output.left = adaptive_left(error_y, config, feedforward_left, correction_left);
    }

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
    if (!valid || suppress_prediction || (frame.status != 1 && frame.status != 3) ||
        frame.sequence != last_frame_id || !std::isfinite(yaw_rate) ||
        std::fabs(yaw_rate) >= 0.3f || age >= fade_end_us || age > now ||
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
    const float age_weight =
        age <= fade_start_us ? 1.0f : float(fade_end_us - age) / float(fade_end_us - fade_start_us);
    const float yaw_weight = std::fmin(1.0f, (0.3f - std::fabs(yaw_rate)) / 0.1f);
    correction_left = clamp_value(gain * relative_shift, limit) * age_weight * yaw_weight;
    predicted_dy = frame.dy - correction_left;
    prediction_used = true;
}
