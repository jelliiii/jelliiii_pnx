#include "remoter_receiver.hpp"
#include "user_config.hpp"
#include "bsp_dwt.hpp"
#include "topic.hpp"

static remotes::dr16::receiver dr16;
static memory::buffer<64> dr16_buffer RAM_D1_BSS;
static remotes::reading dr16_reading{};

static volatile pnxtypes::status dr16_start_result;
static volatile bool dr16_valid = false;
static volatile uint32_t dr16_loop_count = 0;

pnxtypes::status dr16_start()
{
    return dr16.start(user_config::dr16_uart, user_config::dr16_line, dr16_buffer);
}

// 在控制线程中周期调用
bool dr16_read(remotes::reading& output)
{
    const uint32_t now_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

    // now 和 timeout 使用相同单位，这里都是微秒
    return dr16.read(output, now_us, 100000U);
}

void dr16_thread_entry(ULONG thread_input)
{
    dr16_start_result = dr16_start();

    while (1)
    {
        dr16_valid = dr16_start_result == pnxtypes::status::ok && dr16_read(dr16_reading);

        ShootCommand cmd{};
        cmd.time_us = static_cast<uint32_t>(bsp::dwt::timeline_us());

        // 无效时也发布，告诉电机线程立即停止。
        cmd.valid = dr16_valid;

        if (cmd.valid)
        {
            cmd.right_sw = dr16_reading.right_sw;
            cmd.right_y = dr16_reading.right_y;
        }

        shoot_cmd_topic.publish(cmd);

        ++dr16_loop_count;
        tx_thread_sleep(10);
    }
}
