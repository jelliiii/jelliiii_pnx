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

// 退出码对位参数，单位 cm，可在线调整。x 为纵向，y 为横向。
static volatile float exit_distance = 148.75f; // 纵向目标，1435～1540 mm
static volatile float error_x = 5.25f;         // 纵向容差及找卡往返半幅
static volatile float exit_distance_y = 0.0f;  // 横向目标，4 mm
static volatile float error_y = 1.00f;         // 横向容差，允许 -6～14 mm

// 仅搜索退出码时向车头左侧横移。计时单位为微秒，速度单位为 m/s。
static volatile uint32_t exit_search_limit_us = 10'000'000U;
static volatile float exit_search_speed = 0.40f;

// 识别退出码后，视觉对位和小范围往返分别限速。速度单位为 m/s。
static volatile float rfid_max_forward_speed = 0.30f;
static volatile float rfid_max_left_speed = 0.30f;
static volatile float rfid_scan_forward_speed = 0.05f;
static volatile float rfid_scan_left_speed = 0.12f;
static volatile float rfid_yaw_deadzone_deg = 0.25f; // 视觉纠偏死区，单位为度

// TODO:电机 id，底盘参数，电机配置，底盘前进平移旋转最大速度，pid 参数，视觉自动跟随 pid 参数
Chassis::chassis_config _chassis_config{
    0.0375f, 0.160f, 0.134f,
    23.0f, // manual_max_wheel_speed 手动最大轮速 rad/s
    28.0f  // vision_max_wheel_speed 视觉兑换、短时追踪和退出最大轮速 rad/s
};
Chassis chassis(_chassis_config);
motor::dji::config_t motor_config{36.0f, 2000, 2000.0f, 800.0f, 8192}; // 初始化配置可随时修改
// 视觉兑换距离（m）。手动按上选小球、按下选沙包，上电默认沙包。
static volatile float exchange_short_distance = 0.224f;
static volatile float exchange_long_distance = 0.256f;
static bool exchange_short = false;
// 沙包档首次找框，围绕扫码时的朝向往返扫视。任一参数设为 0 停用。
static volatile float bag_scan_angle_deg = 60.0f; // 单侧角度
static volatile float bag_scan_speed = 1.9f;      // rad/s
VisionControlConfig vision_config{exchange_long_distance, 3.0f, 10.0f, 3.0f,
    0.45f, // 纵向速度上限 m/s
    1.2f,  // 横向速度上限 m/s
    0.6f, 0.05f, 0.03f};
// 滚筒转速大小（rad/s），方向由收集、反转按键决定。上电默认左键慢档。
static volatile float roller_slow_speed = 20.0f;
static volatile float roller_fast_speed = 28.0f;
static bool roller_fast = false;
constexpr float KF = 1.1f;             // 速度前馈系数，可改
constexpr float STOP_DISTANCE = 0.16f; // 纵向安全保护距离
constexpr float SLOW_DISTANCE = 0.24f; // 纵向减速距离
// 丢失追踪参数
constexpr uint64_t COAST_TIME_US = 2000000U;
constexpr float COAST_SPEED = 0.8f;
constexpr float COAST_MAX_DISTANCE = 1.5f;
// 短追结束后等待，再沿相反方向搜索一次。时间、距离任一到限即停。
static volatile uint32_t reverse_wait_us = 6'000'000U;
static volatile uint32_t reverse_time_us = 2'000'000U;
static volatile float reverse_speed = 0.50f;        // m/s，填写正值
static volatile float reverse_max_distance = 1.50f; // m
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

struct FollowDiagnostics
{
    uint32_t loop_us{}, peak_loop_us{}, history_resets{}, rejected_frames{}, missing_history{};
};

volatile FollowDiagnostics follow_diag{};
AutoVelocity velocity_debug{};
// 兑换框速度估计器
static TargetVelocityEstimator target_estimator{};
static VelocityHistory velocity_history{};
static PositionFilter position_filter{};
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
float chassis_feedback[3];
float iout[4];

enum class RobotState : uint8_t
{
    MANUAL,   // 遥控控制
    EXCHANGE, // 自动跟随并兑换
    EXIT      // 寻找结束码并退出
};

static RobotState state = RobotState::MANUAL;

enum class ExchangeMode : uint8_t
{
    FAST,
    SLOW
};
// 保留快慢模式，可在兑换前调试修改。L1/L2 只控制铲子。
static volatile ExchangeMode exchange_mode = ExchangeMode::FAST;
static bool shovel_locked = false;
static bool roller_holds_shovel = false;
static bool wait_triangle_release = false;
constexpr uint64_t SLOW_EXCHANGE_US = 60'000'000ULL;
constexpr uint64_t FIELD_LIMIT_US = 60'000'000ULL; // RFID 总禁控保护，独立于卸矿计时
static uint64_t field_start_us = 0;
// 快模式累计全开时间（µs），进入兑换时按档位锁定本轮时长。
static volatile uint32_t ball_unload_time_us = 7'000'000U; // 上键，小球
static volatile uint32_t bag_unload_time_us = 15'000'000U; // 下键，沙包
static uint32_t unload_target_us = 0;
// 累计全开时间中前段不抖动的比例 x，剩余 1-x 抖动。0 全程抖动，1 不抖动。
static volatile float unload_steady_ratio = 0.2f;
static int8_t scan_direction = 0; // 0 先到中心，随后交替接近两个端点
static uint32_t exit_card_sequence = 0;
static uint64_t exit_search_elapsed_us = 0;

static uint64_t auto_start_us = 0;
static uint64_t unload_time_us = 0;
static uint64_t last_update_us = 0;

enum class ExitPhase : uint8_t
{
    SEARCH_RIGHT,
    SEEK_RFID,
    STOPPED, // 故障停车，禁止自动恢复
    WAIT_TAG // 横移到限，原地等待有效退出码
};

static ExitDecay exit_decay{};
static ExitPhase exit_phase = ExitPhase::STOPPED;
static bool field_locked = false;
static bool bag_search = false;
static bool bag_origin_valid = false;
static float bag_origin = 0.0f;
static int8_t bag_direction = 1;
static bool wait_neutral = false;
static ExchangeGate exchange_gate{};

void shovel_set_dump(bool dump);
void shovel_update();
bool shovel_down_ready();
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
    chassis.motors[0].speed_pid.tune(250.0f, 0.12f, 0.0f);
    chassis.motors[1].speed_pid.tune(265.0f, 0.14f, 0.0f);
    chassis.motors[2].speed_pid.tune(265.0f, 0.14f, 0.0f);
    chassis.motors[3].speed_pid.tune(250.0f, 0.1f, 0.0f);
    roller.speed_pid.tune(50.0f, 0.0f, 0.1f);

    // 3.修改电机默认配置
    for (auto& m : chassis.motors)
    {
        m.set_config(motor_config);
        m.speed_pid.max_iout = 1000.0f;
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
    exit_decay = {};
    chassis.set_chassis_vel(0.0f, 0.0f, 0.0f);
    velocity_debug = {};
    exchange_gate = {};
    rear_gate_set_position(GatePosition::CLOSED);
}

static void reset_control(RobotState next, uint64_t now)
{
    safe_stop();

    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    // 模式切换或遥控失联只取消三角键的临时抬铲，保留自锁。
    shovel_set_dump(shovel_locked);

    // 控制状态单独重置，观测按视觉帧连续性维护。
    follow = {};
    velocity_debug = {};
    // 重置自动控制计时
    bag_search = next == RobotState::EXCHANGE && field_locked && !exchange_short;
    bag_direction = 1;
    bag_origin_valid = bag_search && heading::read_yaw(bag_origin);
    auto_start_us = now;
    last_update_us = now;
    if (next == RobotState::EXCHANGE)
    {
        // 进入兑换时只取一次，跟随与后门共用本轮距离。
        unload_target_us = exchange_short ? ball_unload_time_us : bag_unload_time_us;
        const float distance = exchange_short ? exchange_short_distance : exchange_long_distance;
        if (std::isfinite(distance) && distance > STOP_DISTANCE)
        {
            vision_config.distance = distance;
        }
    }
    if (next != RobotState::EXIT)
    {
        unload_time_us = 0;
    }

    scan_direction = 0;
    exit_search_elapsed_us = 0;
    if (next == RobotState::EXIT)
    {
        exit_card_sequence = rfid::read().sequence;
    }
    exit_phase = next == RobotState::EXIT ? ExitPhase::SEARCH_RIGHT : ExitPhase::STOPPED;
    state = next;
}

// 松开滚筒键后仍可能滑转。仅用新反馈确认停稳，失联时继续禁止抬铲。
static void update_roller_hold(bool new_feedback)
{
    static uint64_t stopped_since = 0;
    static uint64_t last_feedback = 0;
    constexpr float stop_speed = 0.3f; // rad/s
    constexpr uint32_t stop_hold_us = 50'000U;
    if (roller.motor_mode == motor::mode::vel)
    {
        roller_holds_shovel = true;
        stopped_since = 0;
        return;
    }
    if (!roller_holds_shovel)
    {
        return;
    }
    if (roller.motor_state != motor::state::online || !std::isfinite(roller.fdb.velocity) ||
        std::fabs(roller.fdb.velocity) >= stop_speed)
    {
        stopped_since = 0;
        return;
    }
    if (new_feedback)
    {
        const auto now = bsp::dwt::timeline_us();
        // 反馈中断的时间不计入连续静止时间。
        if (!stopped_since || now - last_feedback > 10'000U)
        {
            stopped_since = now;
        }
        last_feedback = now;
        if (now - stopped_since >= stop_hold_us)
        {
            roller_holds_shovel = false;
            stopped_since = 0;
        }
    }
}

// 更新状态
static bool update_state()
{
    static bool armed = false;
    static bool wait_l2_release = false;

    const bool received = chassis_sub.read(cmd) == pnxtypes::status::ok;

    const uint64_t now = bsp::dwt::timeline_us();

    // RFID 服务仅在整块数据全为 01 或全为 00 时改变许可，离开卡后保持。
    // RFID 只按本轮首次禁控计时。切到搜码、找卡或故障停车都不重置计时。
    if (field_locked && now - field_start_us >= FIELD_LIMIT_US)
    {
        remotes::set_enabled(true);
    }
    const bool locked = !remotes::enabled();
    // 仅 R1 单独启动的慢模式使用本阶段计时，不能提前结束 RFID 禁控。
    const bool slow_done = !field_locked && !locked && state == RobotState::EXCHANGE &&
                           exchange_mode == ExchangeMode::SLOW &&
                           now - auto_start_us >= SLOW_EXCHANGE_US;
    // R1 启动时遥控本就允许，另查新读到的结束卡，排除进入退出阶段前的旧快照。
    bool finish_card = false;
    if (!field_locked && !locked && state == RobotState::EXIT)
    {
        const auto card = rfid::read();
        finish_card =
            card.sequence != exit_card_sequence && std::all_of(card.data.begin(), card.data.end(),
                                                       [](uint8_t b)
                                                       {
                                                           return b == 0;
                                                       });
    }
    if (locked != field_locked || slow_done || finish_card)
    {
        field_locked = locked;
        if (locked)
        {
            field_start_us = now;
            wait_triangle_release = true;
        }
        else
        {
            // 结束卡或计时到期先解锁，reset_control 按原舵机步长放铲。
            shovel_locked = false;
            wait_l2_release = cmd.l2;
            wait_triangle_release = true;
        }
        armed = false;
        wait_neutral = !locked;
        reset_control(locked ? RobotState::EXCHANGE : RobotState::MANUAL, now);
        return false;
    }

    if (field_locked)
    {
        return true;
    }

    // 遥控器无效或超过100ms没有更新
    const bool fresh = cmd.valid && uint32_t(now - cmd.time_us) < 100000U;
    if (!fresh)
    {
        armed = false;

        reset_control(RobotState::MANUAL, now);

        return false;
    }

    // 手动阶段 L2 抬铲自锁、L1 放下解锁。两键同按或松开时保持原值。
    // 开始 RFID 当拍已在上方切换，兑换和退出全程沿用扫码前的自锁状态。
    if (received && state == RobotState::MANUAL)
    {
        // 滚筒运转时的抬铲请求不能在停转后补执行。
        if (roller_holds_shovel && cmd.l2)
        {
            wait_l2_release = true;
        }
        if (!cmd.l2)
        {
            wait_l2_release = false;
        }
        if (!wait_l2_release && cmd.l1 != cmd.l2)
        {
            shovel_locked = cmd.l2;
        }
    }

    // 上下键只选距离，松开或同时按下保持原档。
    if (received && state == RobotState::MANUAL && cmd.forward != cmd.backward)
    {
        exchange_short = cmd.forward;
    }

    // 左键选慢档，右键选快档。松开或两键同按时保持原档。
    if (received && state == RobotState::MANUAL && cmd.left != cmd.right)
    {
        roller_fast = cmd.right;
    }

    // 扫到 00 或计时结束后先停车，等一条新的回中指令再交还手动控制。
    if (wait_neutral)
    {
        shovel_set_dump(shovel_locked); // 底盘等回中时也接受手动铲子指令
        if (received && !cmd.r1 && cmd.vx == 0.0f && cmd.vy == 0.0f && cmd.wz == 0.0f)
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
static bool manual_control()
{
    chassis.set_chassis_vel(cmd.vx, cmd.vy, cmd.wz);

    const bool received = collector_sub.read(collector_cmd) == pnxtypes::status::ok;
    // 读取 topic 之后再取时间，避免把新消息误判成超时。
    const uint32_t now_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

    const bool valid = collector_cmd.valid && uint32_t(now_us - collector_cmd.time_us) < 100000U;

    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    if (received && valid)
    {
        if (roller_holds_shovel && collector_cmd.shovel_dump)
        {
            wait_triangle_release = true;
        }
        else if (!collector_cmd.shovel_dump)
        {
            wait_triangle_release = false;
        }
    }
    const bool lift = shovel_locked || (valid && !wait_triangle_release && collector_cmd.shovel_dump);
    shovel_set_dump(!roller_holds_shovel && lift);

    rear_gate_set_position(
        valid && collector_cmd.gate_open ? GatePosition::FULL : GatePosition::CLOSED);
    return valid && (collector_cmd.collect || collector_cmd.anticollect);
}

// 清理过往跟随记录
static void reset_follow()
{
    follow = {};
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

    // 取消开门及原先的运动指令
    safe_stop();

    velocity_debug = {};

    // 切换状态
    follow.state = FollowState::COAST;
}

// 短时追踪函数
static void coast_control(uint64_t now, uint64_t dt)
{
    const float travel = std::fabs(chassis.feedback.vx) * static_cast<float>(dt) * 1e-6f;
    float left_speed = 0;
    if (follow.state == FollowState::COAST)
    {
        follow.coast_distance += travel;
        if (now - follow.coast_start_us >= COAST_TIME_US ||
            follow.coast_distance >= COAST_MAX_DISTANCE)
        {
            safe_stop(); // 保留原追踪方向
            follow.state = FollowState::WAIT_REVERSE;
            follow.wait_start_us = now;
            return;
        }
        left_speed = follow.coast_direction * COAST_SPEED;
    }
    else
    {
        if (follow.state == FollowState::WAIT_REVERSE)
        {
            if (now - follow.wait_start_us < reverse_wait_us)
            {
                return; // 进入等待时已停车关门
            }
            follow.state = FollowState::REVERSE_SEARCH;
            follow.reverse_start_us = now;
            follow.reverse_distance = 0;
        }
        else if (follow.state == FollowState::REVERSE_SEARCH)
        {
            follow.reverse_distance += travel;
        }
        else
        {
            stop_follow();
            return;
        }

        const float speed = reverse_speed;
        const float limit = reverse_max_distance;
        if (!std::isfinite(speed) || speed <= 0 || !std::isfinite(limit) || limit <= 0 ||
            now - follow.reverse_start_us >= reverse_time_us || follow.reverse_distance >= limit)
        {
            stop_follow();
            return;
        }
        left_speed = -follow.coast_direction * speed;
    }

    // 更新调试信息
    velocity_debug = {};
    velocity_debug.left = left_speed;

    // 禁止纵向运动和旋转
    chassis.set_chassis_vel(-left_speed, 0.0f, 0.0f);
}

// 只在首次找框时原地扫视。视觉断流、底盘异常和总超时仍由原流程处理。
static void scan_for_bag(uint64_t dt)
{
    const float previous = velocity_debug.yaw;
    safe_stop();
    float yaw;
    if (frame.received_us <= auto_start_us || !heading::read_yaw(yaw))
    {
        return;
    }
    if (!bag_origin_valid)
    {
        bag_origin = yaw;
        bag_origin_valid = true;
    }

    constexpr float pi = 3.14159265f;
    const float angle = bag_scan_angle_deg;
    const float speed = bag_scan_speed;
    if (!std::isfinite(angle) || angle <= 0 || angle > 90 || !std::isfinite(speed) || speed <= 0)
    {
        return;
    }
    const float limit = angle * pi / 180.0f;
    const float offset = std::remainder(yaw - bag_origin, 2.0f * pi);
    // 航向异常或安装方向相反时停止本轮扫视，仍允许视觉接管。
    if (std::fabs(offset) > limit + 5.0f * pi / 180.0f)
    {
        bag_search = false;
        return;
    }
    const float margin = std::min(0.02f, limit * 0.1f);
    if (bag_direction * offset >= limit - margin)
    {
        bag_direction = -bag_direction;
    }
    // 接近端点先减速，再反向。只输出角速度，不移动底盘中心。
    const float max_rate = std::min(speed, vision_config.max_angular_speed);
    const float remaining = limit - bag_direction * offset;
    const float target = bag_direction * std::min(max_rate, 3.0f * remaining);
    constexpr float acceleration = 2.0f; // rad/s²
    const float step = acceleration * std::min(dt, uint64_t{10000}) * 1e-6f;
    velocity_debug.yaw = std::clamp(target, previous - step, previous + step);
    chassis.set_chassis_vel(0.0f, 0.0f, velocity_debug.yaw);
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

    if (bag_search && frame.status == 0)
    {
        scan_for_bag(dt);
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

        // 只有持续收到有效失锁包才允许等待和反向搜索。
        if (follow.state == FollowState::COAST || follow.state == FollowState::WAIT_REVERSE ||
            follow.state == FollowState::REVERSE_SEARCH)
        {
            coast_control(now, dt);
            return;
        }

        // 原本就没有找到目标
        safe_stop();
        return;
    }

    // 3. 收到其他任务的视觉数据
    if (frame.status != 1 || frame.received_us < auto_start_us)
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

    // 异常帧不能触发前馈、开门、旋转或继续靠近。只短时保留已验证的横移。
    if (!position_filter.accepted || position_filter.sequence != frame.sequence)
    {
        auto_debug = 10;
        follow.direction_valid = false;
        const auto check_us = bsp::dwt::timeline_us();
        const auto& ref = position_filter.reference;
        if (position_filter.locked && ref.fresh(check_us) &&
            check_us - ref.received_us <= PositionFilter::hold_us)
        {
            exchange_gate = {};
            rear_gate_set_position(GatePosition::CLOSED);
            // 去掉纵向和旋转后，不能把原本被轮速限幅的横移重新放大。
            const float peak =
                std::fabs(velocity_debug.left) + std::fabs(velocity_debug.forward) +
                std::fabs(velocity_debug.yaw) * (_chassis_config.a + _chassis_config.b);
            if (peak > chassis.wheel_linear_limit())
            {
                velocity_debug.left *= chassis.wheel_linear_limit() / peak;
            }
            velocity_debug.forward = velocity_debug.yaw = 0;
            chassis.set_chassis_vel(-velocity_debug.left, 0, 0);
        }
        else
        {
            safe_stop();
        }
        return;
    }

    // 一旦确认兑换框，后续丢码只走原有跟随和短追流程。
    bag_search = false;
    // 6. 保存最后一次有效信息
    record_follow_history();

    // 7. 保留你原来的运动控制算法
    auto v = calculate_vision_velocity(frame, vision_config, KF * target_left_velocity,
        target_estimator.correction_left);

    const uint32_t age_us = static_cast<uint32_t>(bsp::dwt::timeline_us() - frame.received_us);

    apply_forward_protection(v, frame, age_us);
    reserve_retreat_speed(v, chassis.wheel_linear_limit(), _chassis_config.a + _chassis_config.b);

    velocity_debug = v;

    chassis.set_chassis_vel(-v.left, v.forward, v.yaw);

    // 开门只用真实观测，不用速度预测值或切换前的旧帧。
    if (frame.received_us >= auto_start_us)
    {
        const auto position = exchange_gate.update(frame, vision_config.distance);
        const float ratio = unload_steady_ratio;
        const float steady = std::isfinite(ratio) ? std::clamp(ratio, 0.0f, 1.0f) : 1.0f;
        const uint64_t shake_start_us = static_cast<uint64_t>(unload_target_us * steady);
        // 小球档全程正常开门，只有沙包档在累计全开时间达标后抖动。
        if (!exchange_short && position == GatePosition::FULL &&
            exchange_mode == ExchangeMode::FAST && unload_time_us >= shake_start_us)
        {
            rear_gate_shake(static_cast<uint32_t>(unload_time_us - shake_start_us));
        }
        else
        {
            rear_gate_set_position(position);
        }
    }
}

static void auto_exit(uint64_t now, uint64_t dt)
{
    // 切换前的缓存帧不能触发找卡。停车等码和移动搜码共用下方的时效、位置检查。
    const bool exit_tag = frame.received_us > auto_start_us && frame.status == 3;
    if (exit_phase == ExitPhase::STOPPED || (exit_phase == ExitPhase::WAIT_TAG && !exit_tag))
    {
        safe_stop();
        return;
    }

    // 切换当拍立即横移，不等兑换码对正或视觉回报 2。通信保护由 auto_control 负责。
    if (exit_phase == ExitPhase::SEARCH_RIGHT && !exit_tag)
    {
        // 面向车尾的右侧即车头左侧，底盘 vx 为负。
        const float speed = exit_search_speed;
        velocity_debug = {};
        velocity_debug.left = std::isfinite(speed) && speed > 0.0f ? speed : 0.0f;
        chassis.set_chassis_vel(-velocity_debug.left, 0.0f, 0.0f);
        return;
    }
    if (!vision_fresh_debug || !frame.fresh(now))
    {
        auto_debug = 9;
        safe_stop();
        return;
    }
    // 失锁包和重建位置基准的首帧共用同一段减速时间。
    if (frame.status != 3 || !position_filter.accepted ||
        position_filter.sequence != frame.sequence)
    {
        auto_debug = frame.status == 3 ? 10 : 9;
        if (exit_phase == ExitPhase::SEEK_RFID && chassis.feedback.valid &&
            (frame.status == 2 || frame.status == 3) && exit_decay.apply(now, velocity_debug))
        {
            chassis.set_chassis_vel(-velocity_debug.left, velocity_debug.forward,
                velocity_debug.yaw);
            return;
        }
        safe_stop();
        return;
    }

    const float center = exit_distance / 100.0f;
    const float span = error_x / 100.0f;
    const float center_y = exit_distance_y / 100.0f;
    const float span_y = error_y / 100.0f;
    if (!std::isfinite(center) || !std::isfinite(span) || !(center > span && span > 0) ||
        !std::isfinite(center_y) || !std::isfinite(span_y) || span_y <= 0.0f)
    {
        safe_stop();
        return;
    }
    // 容纳厘米转米及浮点加减的舍入误差，确保两端点均包含在范围内。
    constexpr float rounding_m = 1e-6f;
    constexpr float deg_to_rad = 3.14159265f / 180.0f;
    const float yaw_error = std::remainder(frame.dyaw, 360.0f) * deg_to_rad;
    const bool aligned = std::fabs(frame.dy - center_y) <= span_y + rounding_m &&
                         std::fabs(yaw_error) <= vision_config.angle_tolerance;
    // 有效退出码直接进入三轴闭环。横向和角度误差只参与纠偏、到位判定。
    exit_phase = ExitPhase::SEEK_RFID;
    const float endpoint = 0.9f * span; // 避免比例控制无限逼近端点
    if (aligned)
    {
        if (!scan_direction && std::fabs(frame.dx - center) <= span * 0.25f)
        {
            scan_direction = 1;
        }
        else if (scan_direction && scan_direction * (frame.dx - center) >= endpoint)
        {
            scan_direction = -scan_direction;
        }
    }

    auto cfg = vision_config;
    cfg.distance = center + scan_direction * span;
    cfg.forward_deadzone_m = 0;
    cfg.left_deadzone_m = span_y * 0.5f;
    cfg.max_forward_speed = scan_direction ? rfid_scan_forward_speed : rfid_max_forward_speed;
    cfg.max_left_speed = scan_direction ? rfid_scan_left_speed : rfid_max_left_speed;
    // 对位和往返时都用退出码的 dyaw 连续回正，转向死区独立于到位容差。
    cfg.yaw_deadzone_rad = rfid_yaw_deadzone_deg * deg_to_rad;
    if (!std::isfinite(cfg.max_forward_speed) || cfg.max_forward_speed < 0.0f ||
        !std::isfinite(cfg.max_left_speed) || cfg.max_left_speed < 0.0f ||
        !std::isfinite(cfg.yaw_deadzone_rad) || cfg.yaw_deadzone_rad < 0.0f)
    {
        safe_stop();
        return;
    }
    // 退出按相机原始 dy 居中，关闭后门位置投影不影响转向。
    auto pose = frame;
    pose.dy = frame.dy - center_y;
    cfg.project_yaw = false;
    const auto target = calculate_vision_velocity(pose, cfg);
    // 以实际控制周期平滑搜索横移到跟随的过渡。故障停车不经过斜率限制。
    const float seconds = std::min(dt, uint64_t{10000}) * 1e-6f;
    const auto ramp = [seconds](float current, float goal, float rate)
    {
        const float step = rate * seconds;
        return current + std::clamp(goal - current, -step, step);
    };
    velocity_debug.left = ramp(velocity_debug.left, target.left, 2.5f);
    velocity_debug.forward = ramp(velocity_debug.forward, std::fmax(-0.10f, target.forward), 1.5f);
    velocity_debug.yaw = ramp(velocity_debug.yaw, target.yaw, 4.0f);
    velocity_debug.arrived = aligned && std::fabs(frame.dx - center) <= span + rounding_m;
    velocity_debug.can_unload = false;
    exit_decay.record(frame, now, velocity_debug);
    chassis.set_chassis_vel(-velocity_debug.left, velocity_debug.forward, velocity_debug.yaw);
}

static void auto_control(uint64_t now, uint32_t previous_generation, uint8_t previous_status)
{
    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    // 上一周期的后门指令覆盖这一段时间。丢帧关门后保留累计值，异常调度间隔不计。
    const uint64_t dt = now - last_update_us;
    if (state == RobotState::EXCHANGE)
    {
        follow_diag.loop_us = static_cast<uint32_t>(dt);
        if (dt > follow_diag.peak_loop_us)
        {
            follow_diag.peak_loop_us = static_cast<uint32_t>(dt);
        }
        follow_diag.history_resets = history_reset_count;
    }
    if (state == RobotState::EXCHANGE && exchange_mode == ExchangeMode::FAST &&
        exchange_gate.position == GatePosition::FULL && dt <= 100'000ULL)
    {
        unload_time_us += dt;
        if (unload_time_us >= unload_target_us)
        {
            unload_time_us = unload_target_us;
            // 当拍关门、开始横移，并在本周期末发送退出码请求。
            reset_control(RobotState::EXIT, now);
        }
    }
    if (exit_phase == ExitPhase::SEARCH_RIGHT)
    {
        // 仅累计上一拍的搜码左移指令。停车暂停计时，丢帧不清零。
        if (velocity_debug.left > 0.0f)
        {
            exit_search_elapsed_us += dt;
        }
        // 到限只结束横移。继续请求退出码，确认后直接进入视觉找卡，不重新横移搜码。
        if (exit_search_elapsed_us >= exit_search_limit_us)
        {
            exit_phase = ExitPhase::WAIT_TAG;
        }
    }
    last_update_us = now;

    if (vision_init != pnxtypes::status::ok)
    {
        auto_debug = 2;
        safe_stop();
        return;
    }
    const uint64_t read_us = bsp::dwt::timeline_us();
    // 共用故障保护。寻找 RFID 时若失联或底盘异常，停车并禁止自动恢复前进。
    const bool online = chassis.all_online();
    if (!online || dt > 100'000ULL || !frame.communication_alive(read_us))
    {
        auto_debug = !online ? 4 : (dt > 100'000ULL ? 5 : 3);
        if (state == RobotState::EXIT && exit_phase == ExitPhase::SEEK_RFID)
        {
            exit_phase = ExitPhase::STOPPED;
        }
        stop_follow();
        return;
    }

    const bool discontinuity = frame.generation != previous_generation;
    if (state == RobotState::EXIT)
    {
        auto_debug = 8;
        auto_exit(now, dt);
        return;
    }

    if (state != RobotState::EXCHANGE || !vision_fresh_debug)
    {
        auto_debug = 9;
        stop_follow();
        return;
    }
    // 仅兑换框从可见到失锁允许沿用短时追踪历史。
    const bool exchange_lost = previous_status == 1 && frame.status == 0 &&
                               uint32_t(frame.generation - previous_generation) == 1U &&
                               follow.state == FollowState::TRACKING;
    if (discontinuity && !exchange_lost)
    {
        stop_follow();
        auto_debug = 3;
        return;
    }
    auto_debug = frame.status == 1 ? 7 : 6;
    auto_exchange(now, dt);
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
        iout[i] = chassis.motors[i].speed_pid.i_out;
    }
    chassis_feedback[0] = chassis.feedback.vx;
    chassis_feedback[1] = chassis.feedback.vy;
    chassis_feedback[2] = chassis.feedback.wz;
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
        update_roller_hold(chassis.chassis_motor_manager.update_feedback(roller));
        const bool control_enabled = update_state();
        const auto previous_generation = frame.generation;
        const auto previous_status = frame.status;
        // 所有模式每周期只读一次，手动期间也保持估计器更新。
        chassis_left_velocity = chassis.feedback.valid ? -chassis.feedback.vx : 0.0f;
        vision_fresh_debug = vision_init == pnxtypes::status::ok && vision_read(frame);
        const uint64_t now = bsp::dwt::timeline_us();
        vision_age_ms = frame.sequence ? (now - frame.received_us) * 0.001f : 0.0f;
        vision_total_age_ms = frame.sequence ? frame.total_age_us(now) * 0.001f : 0.0f;

        // 切换目标时不跨代差分。没有有效位姿时禁止沿用旧速度。
        const bool usable = vision_fresh_debug && chassis.feedback.valid &&
                            (frame.status == 1 || frame.status == 3);
        if (!usable || previous_generation != frame.generation)
        {
            position_filter = {};
            target_estimator.reset();
            target_left_velocity = 0;
        }
        if (usable)
        {
            const auto previous = position_filter.reference;
            const bool was_locked = position_filter.locked;
            const bool new_frame = position_filter.sequence != frame.sequence;
            if (!position_filter.update(frame, velocity_history))
            {
                if (new_frame && state == RobotState::EXCHANGE && previous.sequence)
                {
                    follow_diag.rejected_frames = follow_diag.rejected_frames + 1;
                    if (position_filter.history_missing)
                    {
                        follow_diag.missing_history = follow_diag.missing_history + 1;
                    }
                }
                if (!position_filter.locked || !previous.fresh(now) ||
                    now - previous.received_us > PositionFilter::hold_us)
                {
                    target_estimator.reset();
                    target_left_velocity = 0;
                }
            }
            else
            {
                if (!was_locked)
                {
                    target_estimator.update(previous, velocity_history);
                }
                target_left_velocity = target_estimator.update(frame, velocity_history);
                target_estimator.predict(frame, velocity_history, now, chassis.feedback.wz);
            }
        }
        chassis.select_wheel_limit(state != RobotState::MANUAL);
        bool run_roller = false;
        if (control_enabled)
        {
            if (state == RobotState::MANUAL)
            {
                run_roller = manual_control();
            }
            else
            {
                auto_control(bsp::dwt::timeline_us(), previous_generation, previous_status);
            }
        }
        // 每拍只走一步，模式切换和等待摇杆回中期间也保持铲子目标。
        shovel_update();
        // 正反转共用互锁。未启动时同时要求抬铲和滚动，优先抬铲。
        const float speed = roller_fast ? roller_fast_speed : roller_slow_speed;
        if (run_roller &&
            roller.motor_state == motor::state::online && std::isfinite(speed) && speed > 0.0f &&
            shovel_down_ready())
        {
            roller.motor_mode = motor::mode::vel;
            roller.cmd.velocity = collector_cmd.collect ? -speed : speed;
        }

        // 先完成本拍状态切换，避免卸矿达标时又发一次兑换请求。找卡期间继续请求退出码。
        if (vision_init == pnxtypes::status::ok)
        {
            vision_send(state == RobotState::EXIT ? 1 : 0);
        }
        chassis.update(bsp::dwt::timeline_us(), state != RobotState::MANUAL,
            vision_config.max_angular_speed,
            state != RobotState::EXIT && !bag_search); // 扫视只读航向，跟随后恢复纠偏
        if (chassis.feedback.valid)
        {
            velocity_history.push(bsp::dwt::timeline_us(), -chassis.feedback.vx,
                chassis.feedback.vy);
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
