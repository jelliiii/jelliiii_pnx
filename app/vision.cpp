#include "bsp_usart.hpp"
#include "config.hpp"
#include "memory.hpp"
#include "vision.hpp"
#include "bsp_dwt.hpp"
#include <cmath>
#include "tx_api.h"
#include "usart.h"
static memory::buffer<128> vision_buffer RAM_D1_BSS;

static VisionReceiver vision_receiver;
volatile uint32_t vision_rx_bytes = 0;
static void vision_rx_callback(bsp::usart::handle port, uint8_t* data, uint32_t len)
{
    if (port != bsp::usart::handle::usart6 || data == nullptr)
    {
        return;
    }
    vision_rx_bytes += len;
    vision_receiver.push(data, len, bsp::dwt::timeline_us());
}

pnxtypes::status vision_start()
{
    using pnxtypes::status;

    constexpr auto port = bsp::peripherals::usart6;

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

bool vision_read(VisionFrame& output)
{
    const auto previous = tx_interrupt_control(TX_INT_DISABLE);
    output = vision_receiver.latest();
    tx_interrupt_control(previous);

    return output.fresh(bsp::dwt::timeline_us());
}

void vision_send(int command)
{
    static uint64_t last_send_us = 0;
    static int last_command = -1;

    const uint64_t now = bsp::dwt::timeline_us();

    if (command == last_command && now - last_send_us < 100'000ULL)
    {
        return;
    }

    last_command = command;
    last_send_us = now;
    VisionCommand packet{};

    packet.header = 0xA5;
    packet.status = command;
    packet.checksum = static_cast<uint8_t>(packet.header + static_cast<uint8_t>(packet.status));

    bsp::usart::transmit(bsp::usart::handle::usart6, reinterpret_cast<const uint8_t*>(&packet),
        sizeof(packet), 1);
}
