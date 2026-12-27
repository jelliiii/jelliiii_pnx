#include "tx_api.h"
#include "main.h"
#include "topic.hpp"
#include "include/driver_ps2.hpp"
#include "usart.h" // 假设你用了串口打印调试
#include <stdio.h>
#include "msg.hpp"
#include "bsp_dwt.hpp"

PS2_Data_TypeDef ps2;
constexpr float MAX_VX = 1.0f; // 前进最大 2 m/s
constexpr float MAX_VY = 1.0f; // 平移最大 2 m/s
constexpr float MAX_WZ = 3.0f; // 旋转最大 5 rad/s

static ChassisCommand new_cmd{0.0f, 0.0f, 0.0f, false, false};
static CollectorCommand cmd{};

static float normalize_stick(uint8_t raw)
{
    constexpr int center = 128;
    constexpr int deadzone = 5;

    const int value = static_cast<int>(raw) - center;

    if (value > deadzone)
    {
        return static_cast<float>(value - deadzone) / static_cast<float>(127 - deadzone);
    }

    if (value < -deadzone)
    {
        return static_cast<float>(value + deadzone) / static_cast<float>(128 - deadzone);
    }

    return 0.0f;
}

void ps2_task_loop()
{
    PS2_ReadData(&ps2);
    // 2. 简单的逻辑判断示例
    // 判断按键：如果是红灯模式 (0x73)，摇杆数据才有效
    if (ps2.mode == 0x73)
    {
        // 假定：右推LX增大，前推LY减小，右推RX增大。
        new_cmd.vx = normalize_stick(ps2.LX) * MAX_VX;
        new_cmd.vy = -normalize_stick(ps2.LY) * MAX_VY;
        new_cmd.wz = -normalize_stick(ps2.RX) * MAX_WZ;
        new_cmd.forward = ps2.btn1.up;
        new_cmd.backward = ps2.btn1.down;
        new_cmd.left = ps2.btn1.left;
        new_cmd.right = ps2.btn1.right;
        cmd.valid = true;
        cmd.collect = ps2.btn2.square;
        cmd.shovel_dump = ps2.btn2.triangle;
        cmd.gate_open = ps2.btn2.circle;
        cmd.anticollect = ps2.btn2.cross;
        cmd.time_us = static_cast<uint32_t>(bsp::dwt::timeline_us());
    }
    else
    {
        // 不在模拟模式，或者接收机掉线，速度保持为 0 (安全)
        new_cmd.vx = 0.0f;
        new_cmd.vy = 0.0f;
        new_cmd.wz = 0.0f;
        cmd.valid = false;
        new_cmd.forward = false;
        new_cmd.backward = false;
    }
    new_cmd.valid = cmd.valid;

    new_cmd.r1 = cmd.valid && ps2.btn2.R1;
    new_cmd.l1 = cmd.valid && ps2.btn2.L1;
    new_cmd.l2 = cmd.valid && ps2.btn2.L2;

    new_cmd.time_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

    // 发布给底盘（发之前确保 chassis_cmd_topic.init() 已经被调用过了）
    chassis_cmd_topic.publish(new_cmd);
    // 松开按键或数据无效时，也必须发布。
    collector_cmd_topic.publish(cmd);
}

void ps2_thread_entry(ULONG thread_input)
{
    PS2_Init();

    while (1)
    {
        ps2_task_loop();
        tx_thread_sleep(10); // 10ms 读取一次
    }
}
