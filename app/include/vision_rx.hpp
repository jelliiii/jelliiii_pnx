#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

// 已解码的业务快照。图像时钟用于帧间差分，板上时钟用于判断剩余时效。
struct VisionFrame
{
    static constexpr uint32_t max_frame_age_us = 175'000U;
    static constexpr uint32_t rx_timeout_us = 175'000U;

    uint64_t received_us{};
    uint32_t sequence{};
    uint32_t generation{};
    uint32_t image_time_us{}; // 相机 PTS 低 32 位
    uint16_t age_ms{};        // 中行曝光估计至发送前，向上取整
    uint8_t status{};         // bit 0 有效，bit 1 结束码
    float dx{};               // 相机前向，米
    float dy{};               // 相机左向，米
    float dyaw{};             // 法线朝左为正，度

    uint64_t total_age_us(uint64_t now_us) const // 处理图像过期问题
    {
        constexpr uint32_t wire_us = 2'000; // 21 字节，115200 8N1，按整毫秒上取整
        const uint32_t spent_us = age_ms * 1000U + wire_us;
        return sequence && now_us >= received_us ? now_us - received_us + spent_us : UINT64_MAX;
    }

    bool fresh(uint64_t now_us) const
    {
        return total_age_us(now_us) < max_frame_age_us;
    }

    bool communication_alive(uint64_t now_us) const
    {
        return sequence != 0 && now_us >= received_us && now_us - received_us < rx_timeout_us;
    }
};

class VisionReceiver
{
public:
    // 同一接收回调可以交付半帧或多帧。中断写入，线程关中断复制 latest()。
    void push(const uint8_t* data, uint32_t len, uint64_t received_us)
    {
        if (!len || !data)
        {
            return;
        }
        diag.last_chunk_len = len;
        std::memset(diag.last_chunk, 0, sizeof(diag.last_chunk));
        std::memcpy(diag.last_chunk, data,
            len < sizeof(diag.last_chunk) ? len : sizeof(diag.last_chunk));
        for (uint32_t i = 0; i < len; ++i)
        {
            if (used == 0 && data[i] != 0xA5)
            {
                ++diag.skipped_bytes;
                continue;
            }

            bytes[used++] = data[i];
            if (used < sizeof(bytes))
            {
                continue;
            }

            if (decode(received_us))
            {
                used = 0;
                continue;
            }

            ++bad_frames;
            std::memcpy(diag.last_rejected, bytes, sizeof(bytes));
            // 仅诊断旧协议，不接受短帧参与控制。
            uint8_t short_sum = 0;
            for (unsigned j = 0; j < 14; ++j)
            {
                short_sum += bytes[j];
            }
            if (bytes[1] <= 3 && bytes[14] == short_sum && bytes[15] == 0xA5)
            {
                ++diag.possible_15byte;
            }
            uint32_t next = 1;
            while (next < used && bytes[next] != 0xA5)
            {
                ++next;
            }

            used -= next;
            std::memmove(bytes, bytes + next, used);
        }
    }

    const VisionFrame& latest() const
    {
        return current;
    }

    uint32_t bad_frames{};

    struct Diagnostics
    {
        uint32_t skipped_bytes{}, bad_status{}, bad_checksum{}, invalid_pose{};
        uint32_t nonzero_lost{}, duplicate_pts{}, older_pts{}, possible_15byte{};
        uint32_t last_chunk_len{};
        uint8_t last_chunk[32]{};
        uint8_t last_rejected[21]{};
        uint8_t expected_checksum{};
    } diag{};

private:
    VisionFrame current{};
    uint8_t bytes[21]{};
    uint32_t used{};

    bool decode(uint64_t received_us)
    {
        uint8_t sum = 0;
        for (uint32_t i = 0; i < sizeof(bytes) - 1; ++i)
        {
            sum += bytes[i];
        }

        if (bytes[1] > 3)
        {
            diag.expected_checksum = sum;
            ++diag.bad_status;
            return false;
        }
        if (bytes[20] != sum)
        {
            diag.expected_checksum = sum;
            ++diag.bad_checksum;
            return false;
        }

        VisionFrame next{};
        next.status = bytes[1];
        if (next.status & 1)
        {
            // STM32 小端。线路字段不对齐，逐项复制到自然对齐的快照。
            static_assert(sizeof(float) == 4);
            std::memcpy(&next.dx, bytes + 2, 4);
            std::memcpy(&next.dy, bytes + 6, 4);
            std::memcpy(&next.dyaw, bytes + 10, 4);
            std::memcpy(&next.image_time_us, bytes + 14, 4);
            std::memcpy(&next.age_ms, bytes + 18, 2);
            if (!std::isfinite(next.dx) || !std::isfinite(next.dy) || !std::isfinite(next.dyaw))
            {
                ++diag.invalid_pose;
                return false;
            }

            // 无符号差允许正常回绕。重复和逆序包消耗整帧，但不刷新接收时刻。
            const uint32_t delta = next.image_time_us - current.image_time_us;
            if ((current.status & 1) && (delta == 0 || delta >= 0x80000000U))
            {
                if (delta == 0)
                {
                    ++diag.duplicate_pts;
                }
                else
                {
                    ++diag.older_pts;
                }
                return true;
            }
        }
        else
        {
            // 兑换与退出失锁均要求位姿、图像时间戳和帧龄全为零。
            for (uint32_t i = 2; i < sizeof(bytes) - 1; ++i)
            {
                if (bytes[i] != 0)
                {
                    ++diag.nonzero_lost;
                    return false;
                }
            }
        }

        next.received_us = received_us;
        next.sequence = current.sequence + 1;
        next.generation = current.generation;
        // 同一拍先收到 LOST 又收到 TRACK，也要断开前馈和开门确认。
        if (current.sequence &&
            (current.status != next.status || !current.communication_alive(received_us)))
        {
            ++next.generation;
        }

        current = next;
        return true;
    }
};
