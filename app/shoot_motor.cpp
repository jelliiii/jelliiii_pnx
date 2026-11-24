#include "dji_motor.hpp"
#include "m2006.hpp"
#include "dji_manager.hpp"
#include "bsp_dwt.hpp"
#include "topic.hpp"
#include <cmath>

static msg::subscriber<ShootCommand> shoot_sub;
static ShootCommand shoot_cmd{};

struct ShootDebugData
{
    float fric1_vel; // 摩擦轮1 当前速度
    float fric2_vel; // 摩擦轮2 当前速度
    float fric3_vel;
    float trigger_vel;    // 拨弹轮 当前速度
    float trigger_output; // 拨弹轮 PID 输出电流
};

motor::dji::config_t fric_config{1.0f, 5000, 3000.0f, 0.0f, 8192};
motor::dji::config_t trigger_config{36.0f, 5000, 3000.0f, 100.0f, 8192}; // 初始化配置可随时修改
motor::dji::m2006 fric_motor1;
motor::dji::m2006 fric_motor2;
motor::dji::m2006 fric_motor3;
motor::dji::m2006 trigger_motor;

constexpr float friction_speed = 500.0f;
constexpr float manual_speed = 50.0f;
constexpr float continuous_speed = 37.0f;
constexpr float deadband = 0.10f;
constexpr uint32_t command_timeout_us = 100000U;

ShootDebugData shoot_debug;

motor::dji::manager motor_manager;
motor::tx_schedule schedule;

// 底层 CAN 配置 (注意这里用的是 config，不是 fd_config)
// bsp::can::fd_config h723_fric_motor = {bsp::can::handle::fdcan1, bsp::can::id_type::standard};

static pnxtypes::status initialization;
extern pnxtypes::status usart_init;

void motor_init(bsp::can::handle bus)
{
    // 修改默认配置
    fric_motor1.set_config(fric_config);
    fric_motor2.set_config(fric_config);
    fric_motor3.set_config(fric_config);
    trigger_motor.set_config(trigger_config);
    // 2. 把电机注册到总线上（必须在 init 硬件之前！）
    motor_manager.register_motor(fric_motor1, bus, 0x201);
    motor_manager.register_motor(fric_motor2, bus, 0x202);
    motor_manager.register_motor(fric_motor3, bus, 0x203);
    motor_manager.register_motor(trigger_motor, bus, 0x204); // 设置模式
    // 3. 设置安全初始模式
    fric_motor1.motor_mode = motor::mode::relax;
    fric_motor2.motor_mode = motor::mode::relax;
    fric_motor3.motor_mode = motor::mode::relax;
    trigger_motor.motor_mode = motor::mode::relax;

    fric_motor1.cmd.velocity = 0.0f;
    fric_motor2.cmd.velocity = 0.0f;
    fric_motor3.cmd.velocity = 0.0f;
    trigger_motor.cmd.velocity = 0.0f;
    // 初始化 pid 参数
    fric_motor1.speed_pid.tune(87.0f, 0.0f, 0.1f);
    fric_motor2.speed_pid.tune(60.0f, 0.0f, 0.1f);
    fric_motor3.speed_pid.tune(78.0f, 0.0f, 0.1f);
    trigger_motor.speed_pid.tune(60.0f, 0.0f, 0.0f);
    trigger_motor.position_pid.tune(2.5f, 0.0f, 0.1f);
    // 5. 初始化 H7 时钟（DWT等）app_start已经初始化过了

    // DJI 电机使用经典 CAN，即使底层 FDCAN 控制器支持 FD。
    const bsp::can::config can_config{bus, bsp::can::id_type::standard};
    initialization = bsp::can::init(can_config);
    // 设置一下管理器的更新周期
    motor_manager.set_period(0.01f);
}

void remoter_to_shoot()
{
    // 示例速度，单位为驱动配置对应轴的 rad/s。
    motor::dji::motor* motors[] = {&fric_motor1, &fric_motor2, &fric_motor3, &trigger_motor};

    // 每轮先设为放松，后续满足条件再开启。
    // manager.update() 会把 relax 模式的电流输出置零。
    for (auto* m : motors)
    {
        m->motor_mode = motor::mode::relax;
        m->cmd = {};
    }

    if (!shoot_sub.valid())
    {
        shoot_sub = shoot_cmd_topic.subscribe();
    }

    ShootCommand incoming{};
    if (shoot_sub.read(incoming) == pnxtypes::status::ok)
    {
        shoot_cmd = incoming;
    }

    // 没有有效遥控数据，或发布线程停止，全部放松。
    const uint32_t check_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

    if (!shoot_cmd.valid || uint32_t(check_us - shoot_cmd.time_us) >= command_timeout_us)
    {
        return;
    }
    // 上档：全部放松。
    if (shoot_cmd.right_sw == remotes::sw_state::up)
    {
        return;
    }

    // 非法档位也不允许运行。
    if (shoot_cmd.right_sw != remotes::sw_state::mid &&
        shoot_cmd.right_sw != remotes::sw_state::low)
    {
        return;
    }

    // 四个电机反馈都要保持新鲜。
    for (auto* m : motors)
    {
        if (m->motor_state != motor::state::online)
        {
            return;
        }
    }

    // 中档和下档都开启摩擦轮，沿用原来的三个转向。
    fric_motor1.motor_mode = motor::mode::vel;
    fric_motor2.motor_mode = motor::mode::vel;
    fric_motor3.motor_mode = motor::mode::vel;

    fric_motor1.cmd.velocity = friction_speed;
    fric_motor2.cmd.velocity = -friction_speed;
    fric_motor3.cmd.velocity = -friction_speed;

    float feed_speed = 0.0f;

    if (shoot_cmd.right_sw == remotes::sw_state::mid)
    {
        // 中档：右摇杆上下控制拨盘正反转。
        float stick = shoot_cmd.right_y;

        if (!std::isfinite(stick))
        {
            return;
        }

        if (stick > 1.0f)
        {
            stick = 1.0f;
        }
        else if (stick < -1.0f)
        {
            stick = -1.0f;
        }

        if (std::fabs(stick) > deadband)
        {
            feed_speed = stick * manual_speed;
        }
    }
    else
    {
        // 下档：连续低速供弹。
        feed_speed = continuous_speed;
    }

    // 回中时保持拨盘放松。
    if (feed_speed != 0.0f)
    {
        trigger_motor.motor_mode = motor::mode::vel;
        trigger_motor.cmd.velocity = feed_speed;
    }
}

void shoot_task_loop()
{
    const uint32_t now_us = bsp::dwt::timeline_us();

    // 1. 从 manager 信箱读取电机状态
    motor_manager.update_feedback(fric_motor1);
    motor_manager.update_feedback(fric_motor2);
    motor_manager.update_feedback(fric_motor3);
    motor_manager.update_feedback(trigger_motor);

    // 2. 读遥控器（判断模式：下电，拨盘装弹，发射）-> 控制速度
    remoter_to_shoot();

    // 3. 使用 update 统一更新 output
    motor_manager.update();

    // 5. 调用 transmit 统一发送目标电流
    motor_manager.transmit(now_us);
}

void shoot_thread_entry(ULONG thread_input)
{
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);

    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &gpio);

    motor_init(bsp::can::handle::fdcan1);
    // static uint64_t last_can_restart_us = 0;
    while (1)
    {
        shoot_debug.fric1_vel = fric_motor1.fdb.velocity;
        shoot_debug.fric2_vel = -fric_motor2.fdb.velocity;
        shoot_debug.fric3_vel = -fric_motor3.fdb.velocity;
        shoot_debug.trigger_vel = trigger_motor.fdb.velocity;
        HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_3);
        shoot_task_loop();
        tx_thread_sleep(10); // 10ms 控制周期
    }
}
