#include "chassis.hpp"
#include "exchange_gate.hpp"
#include "bsp_can.hpp"
#include "bsp_dwt.hpp"
#include "topic.hpp"
#include "rfid_service.hpp"
#include "vision.hpp"
#include "led.hpp"
#include "tx_api.h"
#include "usart.h"
#include "remoter.hpp"
// TODO:电机 id，底盘参数，电机配置，底盘前进平移旋转最大速度，pid 参数，视觉自动跟随 pid 参数
Chassis::chassis_config _chassis_config{0.0375, 0.160, 0.134, 28.0f}; // 设置物理参数(最大轮速)
Chassis chassis(_chassis_config);
motor::dji::config_t motor_config{36.0f, 2000, 2000.0f, 200.0f, 8192}; // 初始化配置可随时修改
VisionControlConfig vision_config{0.24f, 3.0f, 10.0f, 3.0f,
    0.45f, // 纵向速度上限 m/s
    1.2f,  // 横向速度上限 m/s
    0.6f, 0.05f, 0.03f};
constexpr float collect_speed = -20.0f;
constexpr float button_speed = 0.6f;
static volatile float exit_search_speed = 0.10f; // m/s，正值表示车尾视角向右
constexpr float KF = 1.0f;                       // 速度前馈系数，可改
constexpr float STOP_DISTANCE = 0.16f;           // 纵向安全保护距离
constexpr float SLOW_DISTANCE = 0.24f;           // 纵向减速距离
// 丢失追踪参数
constexpr uint64_t COAST_TIME_US = 600000U;
constexpr float COAST_SPEED = 0.8f;
constexpr float COAST_MAX_DISTANCE = 0.3f;
constexpr float COAST_MIN_POSITION = 0.05f;
constexpr float COAST_MIN_REL_SPEED = 0.15f;
constexpr uint64_t COAST_HISTORY_TIMEOUT_US = 600000U;

motor::dji::m2006 roller{};
static msg::subscriber<ChassisCommand> chassis_sub;
static msg::subscriber<CollectorCommand> collector_sub;
static CollectorCommand collector_cmd{};
static ChassisCommand cmd{};

static pnxtypes::status can_init;
static pnxtypes::status rfid_ready;

static pnxtypes::status vision_init;
static VisionFrame frame{};
bool vision_fresh_debug = false;
float vision_age_ms = 0.0f;
volatile uint8_t auto_debug = 0;
AutoVelocity velocity_debug{};
// 兑换框速度估计器
static TargetVelocityEstimator target_estimator{};
static VelocityHistory velocity_history{};
float vision_total_age_ms = 0.0f; // 含视觉处理及串口传输预算
static float target_left_velocity = 0.0f;
static float chassis_left_velocity = 0.0f;
// 短时追踪
static FollowContext follow{};

struct motor_cp
{
    float cmd;
    float fdb;
    float cur;
    float comd;
};

motor_cp copy[4];
float feedback_age[4];

enum class RobotState : uint8_t
{
    MANUAL,   // 遥控控制
    EXCHANGE, // 自动跟随并兑换
    EXIT      // 寻找结束码并退出
};

static RobotState state = RobotState::MANUAL;

constexpr uint64_t AUTO_TIME_US = 60'000'000ULL; // 自动跟随 60 s
constexpr uint64_t EXIT_LIMIT_US = 10'000'000ULL;
constexpr uint64_t FIELD_LIMIT_US = AUTO_TIME_US + EXIT_LIMIT_US;
static uint64_t field_start_us = 0;
constexpr uint64_t UNLOAD_TIME_US = 20'000'000ULL;
constexpr uint64_t CONFIRM_US = 300'000ULL; // 300ms

static uint64_t auto_start_us = 0;
static uint64_t unload_time_us = 0;
static uint64_t confirm_start_us = 0;
static uint64_t last_update_us = 0;

enum class ExitPhase : uint8_t
{
    SEARCH_RIGHT,
    ALIGN,
    RETREAT,
    STOPPED
};

static ExitPhase exit_phase = ExitPhase::STOPPED;
static bool field_locked = false;
static bool wait_neutral = false;
static bool confirming = false;
static ExchangeGate exchange_gate{};

void shovel_set_dump(bool dump);
void shovel_update();
pnxtypes::status collector_init(bsp::can::handle bus);

void chassis_init(bsp::can::handle bus)
{
    // 1.注册电机按照顺序： 右前，左前，左后，右后
    chassis.chassis_motor_manager.register_motor(chassis.motors[0], bus, 0x202);
    chassis.chassis_motor_manager.register_motor(chassis.motors[1], bus, 0x203);
    chassis.chassis_motor_manager.register_motor(chassis.motors[2], bus, 0x204);
    chassis.chassis_motor_manager.register_motor(chassis.motors[3], bus, 0x205);
    chassis.chassis_motor_manager.register_motor(roller, bus, 0x201);

    // 2.设置 pid 参数
    chassis.motors[0].speed_pid.tune(250.0f, 0.01f, 0.0f);
    chassis.motors[1].speed_pid.tune(250.0f, 0.05f, 0.0f);
    chassis.motors[2].speed_pid.tune(250.0f, 0.05f, 0.0f);
    chassis.motors[3].speed_pid.tune(190.0f, 0.01f, 0.0f);
    roller.speed_pid.tune(50.0f, 0.0f, 0.1f);

    // 3.修改电机默认配置
    for (auto& m : chassis.motors)
    {
        m.set_config(motor_config);
        m.speed_pid.max_iout = 200.0f;
        m.motor_mode = motor::mode::relax;
        m.cmd.velocity = 0.0f;
    }
    roller.set_config(motor_config);
    roller.motor_mode = motor::mode::relax;
    roller.cmd.velocity = 0.0f;
    // 初始化时钟放在 appstart 里面了，防止 ps2 反复初始化
    // 遥控器新创建了一个线程，不用放在底盘里面
    // 设置 pwm 并启动
    collector_init(bus);
    // 5.配置 can 并初始化
    const bsp::can::config can_config{bus, bsp::can::id_type::standard};
    can_init = bsp::can::init(can_config);
    // 6.初始化 topic 以便线程之间通信+注册线程到这个 topic 上
    chassis_sub = chassis_cmd_topic.subscribe();
    collector_sub = collector_cmd_topic.subscribe();
    // 7.初始化 rfid
    rfid_ready = rfid::init();
    // 开启视觉通信
    vision_init = vision_start();
}

// 安全停车
static void safe_stop()
{
    chassis.set_chassis_vel(0.0f, 0.0f, 0.0f);
    exchange_gate = {};
    confirming = false;
    rear_gate_set_position(GatePosition::CLOSED);
}

static void reset_control(RobotState next, uint64_t now)
{
    safe_stop();

    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    shovel_set_dump(false);
    shovel_update();

    // 清除视觉速度估计
    follow = {};

    target_estimator.reset();

    target_left_velocity = 0.0f;
    chassis_left_velocity = 0.0f;

    velocity_debug = {};
    // 重置自动控制计时
    auto_start_us = now;
    last_update_us = now;
    unload_time_us = 0;

    exit_phase = next == RobotState::EXIT ? ExitPhase::SEARCH_RIGHT : ExitPhase::STOPPED;
    state = next;
}

// 更新状态
static bool update_state()
{
    static bool armed = false;

    const bool received = chassis_sub.read(cmd) == pnxtypes::status::ok;

    const uint64_t now = bsp::dwt::timeline_us();

    // RFID 服务仅在整块数据全为 01 或全为 00 时改变许可，离开卡后保持。
    // 总禁控计时跨越 EXCHANGE 和 EXIT，视觉异常或退出停车也不能阻止解禁。
    if (field_locked && now - field_start_us >= FIELD_LIMIT_US)
    {
        remotes::set_enabled(true);
    }
    const bool locked = !remotes::enabled();
    if (locked != field_locked)
    {
        field_locked = locked;
        if (locked)
        {
            field_start_us = now;
        }
        armed = false;
        wait_neutral = !locked;
        reset_control(locked ? RobotState::EXCHANGE : RobotState::MANUAL, now);
        return false;
    }

    if (field_locked)
    {
        // 场地禁控期间忽略摇杆及 R1，重复读到 01 不重启计时。
        if (state == RobotState::EXCHANGE && now - auto_start_us >= AUTO_TIME_US)
        {
            reset_control(RobotState::EXIT, now);
            vision_send(1);
            return false;
        }
        return true;
    }

    // 遥控器无效或超过100ms没有更新
    if (!cmd.valid || uint32_t(now - cmd.time_us) >= 100000U)
    {
        armed = false;

        reset_control(RobotState::MANUAL, now);

        return false;
    }

    // 扫到 00 后先停车，等一条新的回中指令再交还手动控制。
    if (wait_neutral)
    {
        if (received && !cmd.r1 && !cmd.forward && !cmd.backward && cmd.vx == 0.0f &&
            cmd.vy == 0.0f && cmd.wz == 0.0f)
        {
            wait_neutral = false;
            armed = true;
        }
        safe_stop();
        return false;
    }

    if (received)
    {
        // 松开后允许下一次切换
        if (!cmd.r1)
        {
            armed = true;
        }
        else if (armed)
        {
            armed = false;

            const auto next =
                state == RobotState::MANUAL ? RobotState::EXCHANGE : RobotState::MANUAL;

            reset_control(next, now);

            return false;
        }
    }

    return true;
}

// 持续确认函数
static bool confirmed(bool aligned, uint64_t now)
{
    if (!aligned)
    {
        confirming = false;
        return false;
    }

    if (!confirming)
    {
        confirming = true;
        confirm_start_us = now;
    }

    return now - confirm_start_us >= CONFIRM_US;
}

// 纵向安全保护函数
static void apply_forward_protection(AutoVelocity& v, const VisionFrame& frame, uint32_t age_us)
{
    float MAX_APPROACH_SPEED = vision_config.max_forward_speed;

    // 只限制向兑换框靠近的运动
    if (v.forward >= 0.0f)
    {
        return;
    }

    // 已到达最小允许距离
    if (frame.dx <= STOP_DISTANCE)
    {
        v.forward = 0.0f;
        return;
    }

    // 近距离时视觉数据过旧
    if (frame.dx <= 0.30f && age_us >= 40000U)
    {
        v.forward = 0.0f;
        return;
    }

    // 接近目标时逐渐降低允许速度
    if (frame.dx < SLOW_DISTANCE)
    {
        const float ratio = (frame.dx - STOP_DISTANCE) / (SLOW_DISTANCE - STOP_DISTANCE);

        const float speed_limit = MAX_APPROACH_SPEED * ratio;

        if (v.forward < -speed_limit)
        {
            v.forward = -speed_limit;
        }
    }
}

// 手动模式
static void manual_control()
{
    // if (chassis_sub.available())
    // {
    if (cmd.forward)
    {
        chassis.set_chassis_vel(0, button_speed, 0);
    }
    else if (cmd.backward)
    {
        chassis.set_chassis_vel(0, -button_speed, 0);
    }
    else
    {
        chassis.set_chassis_vel(cmd.vx, cmd.vy, cmd.wz);
    }
    // }

    collector_sub.read(collector_cmd);
    // 读取 topic 之后再取时间，避免把新消息误判成超时。
    const uint32_t now_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

    const bool valid = collector_cmd.valid && uint32_t(now_us - collector_cmd.time_us) < 100000U;

    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    if (valid && collector_cmd.collect && roller.motor_state == motor::state::online)
    {
        roller.motor_mode = motor::mode::vel;
        roller.cmd.velocity = collect_speed;
    }
    else if (valid && collector_cmd.anticollect && roller.motor_state == motor::state::online)
    {
        roller.motor_mode = motor::mode::vel;
        roller.cmd.velocity = -collect_speed;
    }

    // 松开或通信超时：铲子放下，后门关闭。
    shovel_set_dump(valid && collector_cmd.shovel_dump);
    shovel_update();
    rear_gate_set_position(
        valid && collector_cmd.gate_open ? GatePosition::FULL : GatePosition::CLOSED);
}

// 清理过往跟随记录
static void reset_follow()
{
    follow = {};

    target_estimator.reset();

    target_left_velocity = 0.0f;
    chassis_left_velocity = 0.0f;

    velocity_debug = {};
}

// 停车并清除过往记录
static void stop_follow()
{
    reset_follow();

    safe_stop();
}

// 记录跟随信息
static void record_follow_history()
{
    // 同一视觉帧只记录一次
    if (frame.sequence == follow.last_sequence)
    {
        return;
    }

    follow.last_sequence = frame.sequence;

    follow.last_left_position = -frame.dy;

    follow.last_relative_velocity = target_estimator.relative_velocity;

    follow.last_target_velocity = target_left_velocity;

    follow.last_seen_us = frame.received_us;

    follow.direction_valid = target_estimator.valid;
}

// 判断是否短时追踪
static bool can_start_coast(uint64_t now)
{
    // 最后一次速度估计必须可靠
    if (!follow.direction_valid)
    {
        return false;
    }

    // 最后一次看到目标已经过去太久
    if (follow.last_seen_us == 0 || now < follow.last_seen_us ||
        now - follow.last_seen_us > COAST_HISTORY_TIMEOUT_US)
    {
        return false;
    }

    // 丢失前必须明显偏离中心
    if (std::fabs(follow.last_left_position) < COAST_MIN_POSITION)
    {
        return false;
    }

    // 相对运动速度必须足够明显
    if (std::fabs(follow.last_relative_velocity) < COAST_MIN_REL_SPEED)
    {
        return false;
    }

    // 相对运动方向必须朝画面外侧
    if (follow.last_left_position * follow.last_relative_velocity <= 0.0f)
    {
        return false;
    }

    // 兑换框自身的估计运动方向也需要一致
    if (follow.last_left_position * follow.last_target_velocity <= 0.0f)
    {
        return false;
    }

    return true;
}

// 进入短时追踪状态函数（包含一些必要的清除）
static void enter_coast(uint64_t now)
{
    // 方向只确定一次
    follow.coast_direction = follow.last_left_position > 0.0f ? 1.0f : -1.0f;

    // 开始计时
    follow.coast_start_us = now;

    // 清空累计距离
    follow.coast_distance = 0.0f;

    // 清除旧的速度估计
    target_estimator.reset();

    target_left_velocity = 0.0f;
    chassis_left_velocity = 0.0f;

    // 取消开门及原先的运动指令
    safe_stop();

    velocity_debug = {};

    // 切换状态
    follow.state = FollowState::COAST;
}

// 短时追踪函数
static void coast_control(uint64_t now, uint64_t dt)
{
    // 必须已经进入COAST状态
    if (follow.state != FollowState::COAST)
    {
        stop_follow();
        return;
    }

    // 按照真实底盘反馈累计移动距离
    follow.coast_distance += std::fabs(chassis.feedback.vx) * static_cast<float>(dt) * 1e-6f;

    // 追踪时间或距离达到上限
    if (now - follow.coast_start_us >= COAST_TIME_US || follow.coast_distance >= COAST_MAX_DISTANCE)
    {
        stop_follow();
        return;
    }

    // 只允许横向运动
    const float left_speed = follow.coast_direction * COAST_SPEED;

    // 更新调试信息
    velocity_debug = {};
    velocity_debug.left = left_speed;

    // 禁止纵向运动和旋转
    chassis.set_chassis_vel(-left_speed, 0.0f, 0.0f);
}

// 自动兑换阶段，每个底盘控制周期调用
static void auto_exchange(uint64_t now, uint64_t dt)
{
    // 1. 底盘反馈异常，禁止短时追踪
    if (!chassis.feedback.valid || !std::isfinite(chassis.feedback.vx))
    {
        stop_follow();
        return;
    }

    // 2. 视觉明确报告兑换框丢失
    if (frame.status == 0)
    {
        // 之前正在正常跟随
        if (follow.state == FollowState::TRACKING)
        {
            // 判断是否可以进入短时追踪
            if (can_start_coast(now))
            {
                enter_coast(now);
            }
            else
            {
                stop_follow();
                return;
            }
        }

        // 已经进入短时追踪
        if (follow.state == FollowState::COAST)
        {
            coast_control(now, dt);
            return;
        }

        // 原本就没有找到目标
        safe_stop();
        return;
    }

    // 3. 收到其他任务的视觉数据
    if (frame.status != 1)
    {
        stop_follow();
        return;
    }

    // 4. 首次识别或重新识别到目标
    if (follow.state != FollowState::TRACKING)
    {
        reset_follow();

        follow.state = FollowState::TRACKING;
    }

    // 5. 正常视觉跟随
    chassis_left_velocity = -chassis.feedback.vx;

    target_left_velocity = target_estimator.update(frame, velocity_history);
    target_estimator.predict(frame, velocity_history, bsp::dwt::timeline_us(), chassis.feedback.wz);

    // 6. 保存最后一次有效信息
    record_follow_history();

    // 7. 保留你原来的运动控制算法
    auto v = calculate_vision_velocity(frame, vision_config, KF * target_left_velocity,
        target_estimator.correction_left);

    const uint32_t age_us = static_cast<uint32_t>(bsp::dwt::timeline_us() - frame.received_us);

    apply_forward_protection(v, frame, age_us);
    reserve_retreat_speed(v, _chassis_config.wheel_radius * _chassis_config.max_wheel_speed,
        _chassis_config.a + _chassis_config.b);

    velocity_debug = v;

    chassis.set_chassis_vel(-v.left, v.forward, v.yaw);

    // 开门只用真实观测，不用速度预测值或切换前的旧帧。
    if (frame.received_us >= auto_start_us)
    {
        rear_gate_set_position(exchange_gate.update(frame, vision_config.distance));
    }
}

// 自动退出阶段
static void auto_exit(uint64_t now)
{
    constexpr float align_limit = 0.10f;
    constexpr float retreat_vy = -0.40f;
    constexpr float center_tolerance = 0.02f;

    // 保留退出运动时限，停车后等待 00 或总禁控超时。
    if (now - auto_start_us >= EXIT_LIMIT_US || exit_phase == ExitPhase::STOPPED)
    {
        exit_phase = ExitPhase::STOPPED;
        safe_stop();
        return;
    }

    if (frame.received_us < auto_start_us)
    {
        safe_stop();
        return;
    }

    // 搜索中或重新丢码时，取消居中确认并向车尾视角的右侧横移。
    if (frame.status == 2)
    {
        exit_phase = ExitPhase::SEARCH_RIGHT;
        confirming = false;
        const float speed = exit_search_speed;
        chassis.set_chassis_vel(std::isfinite(speed) && speed > 0.0f ? -speed : 0.0f, 0.0f, 0.0f);
        return;
    }
    if (frame.status != 3)
    {
        safe_stop();
        return;
    }

    // 退出码只看中心偏移，不使用兑换距离投影。允许小幅反向修正过冲。
    if (std::fabs(frame.dy) > center_tolerance)
    {
        exit_phase = ExitPhase::ALIGN;
        confirming = false;
        const float vx = std::fmin(align_limit, std::fmax(-align_limit, 3.0f * frame.dy));
        chassis.set_chassis_vel(vx, 0.0f, 0.0f);
        return;
    }

    if (exit_phase != ExitPhase::RETREAT)
    {
        exit_phase = ExitPhase::ALIGN;
        if (!confirmed(true, now))
        {
            chassis.set_chassis_vel(0.0f, 0.0f, 0.0f);
            return;
        }
        exit_phase = ExitPhase::RETREAT;
    }
    chassis.set_chassis_vel(0.0f, retreat_vy, 0.0f);
}

// 两个自动阶段统一控制
static void auto_control(uint64_t now)
{
    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    shovel_set_dump(false);
    shovel_update();

    const uint64_t dt = now - last_update_us;
    last_update_us = now;

    // 退出过程中失锁或故障停车后，必须重新确认居中。
    if (state == RobotState::EXIT && exit_phase == ExitPhase::RETREAT && !confirming)
    {
        exit_phase = ExitPhase::ALIGN;
    }

    if (vision_init != pnxtypes::status::ok)
    {
        auto_debug = 2;
        safe_stop();
        return;
    }
    vision_send(state == RobotState::EXCHANGE ? 0 : 1);

    const uint32_t previous_generation = frame.generation;
    const uint8_t previous_status = frame.status;
    vision_fresh_debug = vision_read(frame);
    const uint64_t read_us = bsp::dwt::timeline_us();
    vision_age_ms = frame.sequence ? (read_us - frame.received_us) * 0.001f : 0.0f;
    vision_total_age_ms = frame.sequence ? frame.total_age_us(read_us) * 0.001f : 0.0f;
    // 1. 通信中断
    if (!frame.communication_alive(read_us))
    {
        auto_debug = 3;
        stop_follow();
        return;
    }

    // 2. 图像过期
    if (!vision_fresh_debug)
    {
        auto_debug = 9;
        stop_follow();
        return;
    }

    // 3. 判断是否为一次正常的兑换框丢失
    const bool exchange_lost = state == RobotState::EXCHANGE && previous_status == 1 &&
                               frame.status == 0 &&
                               uint32_t(frame.generation - previous_generation) == 1U &&
                               follow.state == FollowState::TRACKING;

    // 4. 跟踪连续性变化
    if (frame.generation != previous_generation &&
        !(state == RobotState::EXIT && frame.status == 2))
    {
        // 只有正常的兑换框丢失允许保留历史信息
        if (!exchange_lost)
        {
            stop_follow();

            auto_debug = 3;
            return;
        }
    }
    if (!chassis.all_online())
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        auto_debug = 4;
        safe_stop();
        return;
    }

    if (dt > 100'000ULL)
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        auto_debug = 5;
        safe_stop();
        return;
    }

    if (state == RobotState::EXCHANGE)
    {
        auto_debug = frame.status == 1 ? 7 : 6;
        auto_exchange(now, dt);
    }
    else if (state == RobotState::EXIT)
    {
        auto_debug = 8;
        auto_exit(now);
    }
    else
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        auto_debug = 9;
        safe_stop();
    }
}

// CAN 故障保持红闪优先，兑换蓝闪，退出黄闪，手动绿灯常亮。
static void update_status_light()
{
    static bool error_seen = false;
    static RobotState previous = RobotState::MANUAL;
    static bool initialized = false;
    static bool lit = true;
    static uint32_t last_flash_ms = 0;

    auto* sem = bsp::can::err_sem(bsp::can::handle::can1);
    const bool error_now =
        bsp::can::current_status(bsp::can::handle::can1) != pnxtypes::status::ok ||
        (sem != nullptr && tx_semaphore_get(sem, TX_NO_WAIT) == TX_SUCCESS);
    const uint32_t now_ms = HAL_GetTick();
    if (!error_seen && (error_now || !initialized || state != previous))
    {
        error_seen = error_now;
        previous = state;
        initialized = true;
        lit = true;
        last_flash_ms = now_ms;
        if (!error_seen && state == RobotState::MANUAL)
        {
            led::on(led::color::green);
            return;
        }
    }
    else if ((error_seen || state != RobotState::MANUAL) &&
             uint32_t(now_ms - last_flash_ms) >= 200U)
    {
        last_flash_ms = now_ms;
        lit = !lit;
    }
    else
    {
        return;
    }

    if (lit)
    {
        const auto color = state == RobotState::EXIT ? led::color::yellow : led::color::blue;
        led::on(error_seen ? led::color::red : color);
    }
    else
    {
        led::all_off();
    }
}

// 打印曲线
void print()
{
    for (int i = 0; i < 4; i++)
    {
        feedback_age[i] = chassis.motors[i].feedback_age();
        copy[i] = {chassis.motors[i].cmd.velocity, chassis.motors[i].fdb.velocity,
            chassis.motors[i].fdb.torque_current_raw, chassis.motors[i].output()};
    }
}

// 底盘线程
void chassis_thread_entry(ULONG thread_input)
{
    led::init();
    led::all_off();
    led::on(led::color::green);
    chassis_init(bsp::can::handle::can1);
    state = RobotState::MANUAL;
    while (1)
    {
        chassis.chassis_motor_manager.update_feedback(roller);
        if (update_state())
        {
            if (state == RobotState::MANUAL)
            {
                manual_control();
            }
            else
            {
                auto_control(bsp::dwt::timeline_us());
            }
        }
        chassis.update(bsp::dwt::timeline_us());
        if (chassis.feedback.valid)
        {
            velocity_history.push(bsp::dwt::timeline_us(), -chassis.feedback.vx);
        }
        else
        {
            velocity_history.clear();
        }
        print();
        update_status_light();

        tx_thread_sleep(1);
    }
}
