#pragma once
#include <cmath>
#include <cstdint>

static int history_reset_count = 0;

// 由底盘线程独占。向左为正，所有时间均为板上微秒。
class VelocityHistory
{
    struct Sample
    {
        uint64_t time;
        float speed;
        float forward; // 车头方向为正
    };

    // 仅在已有两端实测值时跨短调度间隙插值。末端外推仍限制为 5 ms。
    static constexpr uint64_t reset_gap_us = 10000;
    static constexpr unsigned capacity = 320;
    Sample samples[capacity]{};
    unsigned head = 0;
    unsigned count = 0;

public:
    void clear()
    {
        count = 0;
    }

    void push(uint64_t time, float speed, float forward = 0)
    {
        if (!std::isfinite(speed) || !std::isfinite(forward))
        {
            clear();
            return;
        }
        if (count && (time <= samples[head].time || time - samples[head].time >= reset_gap_us))
        {
            clear();
            history_reset_count++;
        }
        head = (head + 1) % capacity;
        samples[head] = {time, speed, forward};
        if (count < capacity)
        {
            ++count;
        }
    }

    // 两次图像曝光之间的底盘位移
    //  区间端点线性插值，梯形积分。最后一次反馈到当前最多保持 5 ms。
    bool displacement(uint64_t begin, uint64_t end, float& meters) const
    {
        return integrate<&Sample::speed>(begin, end, meters);
    }

    bool forward_displacement(uint64_t begin, uint64_t end, float& meters) const
    {
        return integrate<&Sample::forward>(begin, end, meters);
    }

private:
    template<float Sample::*axis>
    bool integrate(uint64_t begin, uint64_t end, float& meters) const
    {
        if (!count || begin >= end ||
            begin < samples[(head + capacity + 1 - count) % capacity].time)
        {
            return false;
        }
        unsigned index = head;
        float sum = 0;
        if (end > samples[index].time)
        {
            if (end - samples[index].time > 5000)
            {
                return false;
            }
            const auto start = begin > samples[index].time ? begin : samples[index].time;
            sum = (samples[index].*axis) * float(end - start);
            end = start;
        }
        while (end > begin)
        {
            const auto& b = samples[index];
            index = index ? index - 1 : capacity - 1;
            const auto& a = samples[index];
            if (end <= a.time)
            {
                continue;
            }
            const auto start = begin > a.time ? begin : a.time;
            const float fraction =
                0.5f * float((start - a.time) + (end - a.time)) / float(b.time - a.time);
            sum += ((a.*axis) + fraction * ((b.*axis) - (a.*axis))) * float(end - start);
            end = start;
        }
        meters = sum * 1e-6f;
        return true;
    }
};
