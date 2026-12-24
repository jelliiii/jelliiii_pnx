#include "chassis.hpp"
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
Chassis::chassis_config _chassis_config{0.0375, 0.160, 0.134, 20.0f}; // 设置物理参数(最大轮速)
Chassis chassis(_chassis_config);
motor::dji::config_t motor_config{36.0f, 2000, 2000.0f, 200.0f, 8192}; // 初始化配置可随时修改
VisionControlConfig vision_config{0.20f, 6.0f, 10.0f, 5.0f, 1.0f, 1.0f, 0.05f, 0.03f}; // 有待实际测
constexpr float collect_speed = -20.0f;
constexpr float button_speed = 0.6f;
constexpr float KF = 0.6f; // 速度前馈系数，可改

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
volatile uint8_t auto_debug = 0;
AutoVelocity velocity_debug{};
// 兑换框速度估计器
static TargetVelocityEstimator target_estimator{};
static uint32_t vision_frame_id = 0;
static uint32_t vision_frame_time_us = 0;
static float target_left_velocity = 0.0f;
static float chassis_left_velocity = 0.0f;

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

constexpr uint64_t AUTO_TIME_US = 60'000'000ULL; // 60s
constexpr uint64_t UNLOAD_TIME_US = 20'000'000ULL;
constexpr uint64_t CONFIRM_US = 300'000ULL; // 300ms

static uint64_t auto_start_us = 0;
static uint64_t unload_time_us = 0;
static uint64_t confirm_start_us = 0;
static uint64_t last_update_us = 0;

static bool confirming = false;
static bool gate_open = false;

void shovel_set_dump(bool dump);
void rear_gate_set_open(bool open);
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
    chassis.motors[1].speed_pid.tune(200.0f, 0.01f, 0.0f);
    chassis.motors[2].speed_pid.tune(150.0f, 0.01f, 0.0f);
    chassis.motors[3].speed_pid.tune(150.0f, 0.01f, 0.f);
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

static void safe_stop()
{
    chassis.set_chassis_vel(0.0f, 0.0f, 0.0f);
    gate_open = false;
    confirming = false;
    rear_gate_set_open(false);
}

static void reset_control(RobotState next, uint64_t now)
{
    safe_stop();

    roller.cmd = {};
    roller.motor_mode = motor::mode::relax;

    shovel_set_dump(false);
    shovel_update();

    // 清除视觉速度估计
    target_estimator.reset();

    target_left_velocity = 0.0f;
    chassis_left_velocity = 0.0f;

    velocity_debug = {};

    // 重置自动控制计时
    auto_start_us = now;
    last_update_us = now;
    unload_time_us = 0;

    state = next;
}

// 更新状态
static bool update_state()
{
    static bool armed = false;

    const bool received = chassis_sub.read(cmd) == pnxtypes::status::ok;

    const uint64_t now = bsp::dwt::timeline_us();

    // 遥控器无效或超过100ms没有更新
    if (!cmd.valid || uint32_t(now - cmd.time_us) >= 100000U)
    {
        armed = false;

        reset_control(RobotState::MANUAL, now);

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
} // 持续确认函数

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
    rear_gate_set_open(valid && collector_cmd.gate_open);
}

static uint64_t exit_start_us = 0;
static bool exit_found = false;

// 自动兑换阶段，每个底盘控制周期调用
static void auto_exchange(uint64_t now, uint64_t dt)
{
    // 未找到兑换码，或者视觉任务不匹配
    if (frame.status != 1 || !chassis.feedback.valid)
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        chassis_left_velocity = 0.0f;
        safe_stop();
        return;
    }
    chassis_left_velocity = -chassis.feedback.vx;
    // 预测兑换框速度
    target_left_velocity = target_estimator.update(frame.dy, chassis_left_velocity,
        vision_frame_time_us, vision_frame_id);
    // 持续跟随
    const auto v = calculate_vision_velocity(frame, vision_config, KF * target_left_velocity);
    velocity_debug = v;
    chassis.set_chassis_vel(-v.left, v.forward, v.yaw);

    // 已开门且仍然满足投放条件
    if (gate_open && v.can_unload)
    {
        unload_time_us += dt;

        // 累计投放满20秒
        // if (unload_time_us >= UNLOAD_TIME_US)
        // {
        //     safe_stop();
        //     state = RobotState::EXIT;
        //     exit_start_us = now;
        //     exit_found = false;
        // }

        return;
    }

    // 已开门但偏离目标，重新确认
    if (gate_open)
    {
        confirming = false;
    }

    gate_open = confirmed(v.arrived, now);
    rear_gate_set_open(gate_open);
}

// 自动退出阶段
static void auto_exit(uint64_t now)
{
    constexpr float search_vx = 0.10f;
    constexpr float retreat_vy = 0.10f;
    constexpr uint64_t exit_limit_us = 10'000'000ULL;

    if (now - exit_start_us >= exit_limit_us || frame.status != 3)
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        safe_stop();
        if (frame.status == 2 && !exit_found && now - exit_start_us < exit_limit_us)
        {
            chassis.set_chassis_vel(search_vx, 0, 0);
        }
        return;
    }

    exit_found = true;
    const auto v = calculate_vision_velocity(frame, vision_config);
    // 退出时只对齐横向和朝向，纵向距离随驶向 RFID 而改变。
    const bool aligned = std::fabs(frame.dy) <= vision_config.position_tolerance &&
                         std::fabs(v.yaw) <= vision_config.kp_angle * vision_config.angle_tolerance;
    const float vy = confirmed(aligned, now) ? retreat_vy : 0.0f;
    chassis.set_chassis_vel(-v.left, vy, v.yaw);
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

    if (now - auto_start_us >= AUTO_TIME_US)
    {
        auto_debug = 1;
        // safe_stop();
        // return;
    }

    if (vision_init != pnxtypes::status::ok)
    {
        auto_debug = 2;
        safe_stop();
        return;
    }
    vision_send(state == RobotState::EXCHANGE ? 0 : 1);

    vision_fresh_debug = vision_read(frame, vision_frame_time_us, vision_frame_id);

    if (!vision_fresh_debug)
    {
        target_estimator.reset();
        target_left_velocity = 0.0f;
        auto_debug = 3;
        safe_stop();
        return;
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

// 闪灯通知 can 总线
void can_status_light()
{
    static bool error_seen = false;
    static uint32_t last_flash_ms = 0;

    auto* sem = bsp::can::err_sem(bsp::can::handle::can1);

    const bool error_now =
        bsp::can::current_status(bsp::can::handle::can1) != pnxtypes::status::ok ||
        (sem != nullptr && tx_semaphore_get(sem, TX_NO_WAIT) == TX_SUCCESS);

    if (error_now && !error_seen)
    {
        error_seen = true;

        led::all_off();           // 熄灭绿灯
        led::on(led::color::red); // 立即亮红灯
        last_flash_ms = HAL_GetTick();
    }

    const uint32_t now_ms = HAL_GetTick();

    if (error_seen && uint32_t(now_ms - last_flash_ms) >= 200U)
    {
        last_flash_ms = now_ms;
        led::toggle(led::color::red);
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
        const uint64_t now = bsp::dwt::timeline_us();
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
        // update_state(now);
        // if (rfid_ready != pnxtypes::status::ok)
        // {
        //     safe_stop();
        //     roller.motor_mode = motor::mode::relax;
        // }
        // else if (state == RobotState::MANUAL)
        // {
        // manual_control();
        // }
        // else
        // {

        // auto_control(now);
        // }

        chassis.update(bsp::dwt::timeline_us());
        print();
        can_status_light();

        tx_thread_sleep(1);
    }
}
