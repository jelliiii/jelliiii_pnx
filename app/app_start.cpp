
#include "bsp_can.hpp"
#include "bsp_dwt.hpp"
#include "topic.hpp"
#include "heading.hpp"

static TX_THREAD shoot_thread;
static uint8_t shoot_thread_stack[4096];
extern void shoot_thread_entry(ULONG thread_input);

static TX_THREAD ps2_thread;
static uint8_t ps2_thread_stack[4096];
extern void ps2_thread_entry(ULONG thread_input);

static TX_THREAD chassis_thread;
static uint8_t chassis_thread_stack[4096];
extern void chassis_thread_entry(ULONG thread_input);

static TX_THREAD dr16_thread;
static uint8_t dr16_thread_stack[4096];
extern void dr16_thread_entry(ULONG thread_input);

void shoot_task_start()
{
    tx_thread_create(&shoot_thread, "shoot_task", shoot_thread_entry, 0, shoot_thread_stack,
        sizeof(shoot_thread_stack), 5, 5, TX_NO_TIME_SLICE, TX_AUTO_START);
}

void ps2_task_start()
{
    tx_thread_create(&ps2_thread, "ps2_task", ps2_thread_entry, 0, ps2_thread_stack,
        sizeof(ps2_thread_stack), 3, 3, TX_NO_TIME_SLICE, TX_AUTO_START);
}

void chassis_task_start()
{
    tx_thread_create(&chassis_thread, "chassis_task", chassis_thread_entry, 0, chassis_thread_stack,
        sizeof(chassis_thread_stack), 6, 6, TX_NO_TIME_SLICE, TX_AUTO_START);
}

void dr16_task_start()
{
    tx_thread_create(&dr16_thread, "dr16_task", dr16_thread_entry, 0, dr16_thread_stack,
        sizeof(dr16_thread_stack), 4, 4, TX_NO_TIME_SLICE, TX_AUTO_START);
}

extern "C" void app_start()
{
    if (shoot_cmd_topic.init() != pnxtypes::status::ok)
    {
        return;
    }
    if (chassis_cmd_topic.init() != pnxtypes::status::ok)
    {
        return;
    }
    if (collector_cmd_topic.init() != pnxtypes::status::ok)
    {
        return;
    }
    bsp::dwt::init();
    heading::start();
    ps2_task_start();
    // shoot_task_start();
    // dr16_task_start();
    chassis_task_start();
}
