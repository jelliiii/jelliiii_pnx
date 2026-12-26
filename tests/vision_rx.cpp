#include "vision_rx.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>

using Packet = std::array<uint8_t, 21>;

// 固定样例不经过接收端的编码或校验逻辑。
constexpr Packet sample{0xA5, 0x01, 0, 0, 0, 0x3F, 0, 0, 0x80, 0xBE, 0, 0, 0xF0, 0xC1, 0, 0x80,
    0xFF, 0xFF, 61, 0, 0x8F};

Packet track(uint32_t pts, uint8_t status = 1, uint16_t age = 61)
{
    Packet p = sample;
    p[1] = status;
    for (unsigned i = 0; i < 4; i++)
    {
        p[14 + i] = static_cast<uint8_t>(pts >> (8 * i));
    }
    p[18] = static_cast<uint8_t>(age);
    p[19] = static_cast<uint8_t>(age >> 8);
    p.back() = 0;
    for (unsigned i = 0; i < p.size() - 1; i++)
    {
        p.back() += p[i];
    }
    return p;
}

void check_stream()
{
    for (unsigned split = 0; split <= sample.size(); split++)
    {
        VisionReceiver rx;
        rx.push(sample.data(), split, 1000);
        rx.push(sample.data() + split, sample.size() - split, 1000);
        const auto& f = rx.latest();
        assert(f.sequence == 1 && f.status == 1 && f.received_us == 1000);
        assert(f.dx == 0.5f && f.dy == -0.25f && f.dyaw == -30.0f);
        assert(f.image_time_us == 0xFFFF8000U && f.age_ms == 61);
    }

    VisionReceiver rx;
    const auto invalid_status = track(12345, 4);
    rx.push(invalid_status.data(), invalid_status.size(), 1000);
    auto damaged = sample;
    damaged[6] ^= 1;
    rx.push(damaged.data(), damaged.size(), 2000);
    assert(!rx.latest().fresh(2000));
    rx.push(sample.data(), sample.size(), 3000);
    assert(rx.latest().sequence == 1 && rx.latest().fresh(3000));
}

void check_timing()
{
    VisionReceiver rx;
    const auto& f = rx.latest();
    rx.push(sample.data(), sample.size(), 34000);
    const auto first = f;
    const auto wrapped = track(565);
    rx.push(wrapped.data(), wrapped.size(), 34000);
    // 两包同时到达，图像时间差仍是 33333 us。
    assert(f.received_us == first.received_us && f.image_time_us - first.image_time_us == 33333);
    assert(f.sequence == 2 && f.image_time_us == 565 && f.generation == first.generation);
    rx.push(sample.data(), sample.size(), 67000);
    rx.push(wrapped.data(), wrapped.size(), 100000);
    assert(f.sequence == 2 && f.received_us == 34000);
    // 61 ms 相机年龄 + 2 ms 传输预算，剩余 112 ms。
    assert(f.fresh(145999) && !f.fresh(146000));
    assert(f.communication_alive(208999) && !f.communication_alive(209000));
    rx.push(wrapped.data(), wrapped.size(), 300000);
    assert(!f.fresh(300000));
    const auto resumed = track(300565);
    rx.push(resumed.data(), resumed.size(), 334000);
    assert(f.fresh(334000) && f.generation != first.generation);
    assert(!f.fresh(334000 + (1ULL << 32)));

    VisionReceiver expired;
    const auto stale = track(12345, 1, 173);
    expired.push(stale.data(), stale.size(), 5000);
    assert(!expired.latest().fresh(5000));
}

void check_continuity()
{
    VisionReceiver rx;
    const auto& f = rx.latest();
    rx.push(sample.data(), sample.size(), 1000);
    const auto before_loss = f.generation;
    std::array<uint8_t, 42> burst{0xA5, 0};
    burst[20] = 0xA5;
    const auto next = track(565);
    std::copy(next.begin(), next.end(), burst.begin() + 21);
    rx.push(burst.data(), burst.size(), 34000);
    assert(f.sequence == 3 && f.status == 1 && f.generation != before_loss);
    const auto before_switch = f.generation;
    const auto exit = track(33898, 3);
    rx.push(exit.data(), exit.size(), 67000);
    assert(f.status == 3 && f.generation != before_switch);
    const auto reboot = track(42, 3);
    rx.push(reboot.data(), reboot.size(), 98000);
    assert(f.image_time_us == 33898);
    auto searching = track(123456, 2, 70);
    searching.back() ^= 1;
    rx.push(searching.data(), searching.size(), 99000);
    assert(f.status == 3);
    searching.back() ^= 1;
    rx.push(searching.data(), searching.size(), 99500);
    assert(f.status == 3 && f.received_us == 67000 && rx.diag.nonzero_lost == 1);
    for (unsigned i = 2; i < 20; ++i)
    {
        Packet invalid{0xA5, 2};
        invalid[i] = 1;
        invalid.back() = 0xA8;
        rx.push(invalid.data(), invalid.size(), 99600);
        assert(f.status == 3 && f.received_us == 67000);
    }
    Packet lost{0xA5, 2};
    lost.back() = 0xA7;
    rx.push(lost.data(), lost.size(), 100000);
    assert(f.status == 2 && f.dx == 0 && f.dy == 0 && f.dyaw == 0);
    assert(f.fresh(272999) && !f.fresh(273000));
    rx.push(reboot.data(), reboot.size(), 103000);
    assert(f.image_time_us == 42 && f.fresh(103000));
}

void check_diagnostics()
{
    VisionReceiver rx;
    uint8_t old[15]{0xA5, 1};
    old[14] = 0xA6;
    rx.push(old, 15, 1000);
    rx.push(old, 15, 2000);
    assert(rx.diag.possible_15byte == 1 && rx.latest().sequence == 0);
    assert(rx.diag.bad_checksum == 1 && rx.diag.last_rejected[15] == 0xA5);
    VisionReceiver other;
    const auto lost = track(123, 0);
    other.push(lost.data(), lost.size(), 3000);
    assert(other.diag.nonzero_lost == 1);
    other.push(sample.data(), sample.size(), 4000);
    other.push(sample.data(), sample.size(), 5000);
    assert(other.diag.duplicate_pts == 1 && other.latest().received_us == 4000);
}

int main()
{
    check_diagnostics();
    check_stream();
    check_timing();
    check_continuity();
}
