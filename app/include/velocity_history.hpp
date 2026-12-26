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
    };

    static constexpr unsigned capacity = 320;
    Sample samples[capacity]{};
    unsigned head = 0;
    unsigned count = 0;

public:
    void clear()
    {
        count = 0;
    }

    void push(uint64_t time, float speed)
    {
        if (!std::isfinite(speed))
        {
            clear();
            return;
        }
        if (count && (time <= samples[head].time || time - samples[head].time > 5000))
        {
            clear();
            history_reset_count++;
        }
        head = (head + 1) % capacity;
        samples[head] = {time, speed};
        if (count < capacity)
        {
            ++count;
        }
    }

    // 两次图像曝光之间的底盘位移
    //  区间端点线性插值，梯形积分。最后一次反馈到当前最多保持 5 ms。
    bool displacement(uint64_t begin, uint64_t end, float& meters) const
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
            sum = samples[index].speed * float(end - start);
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
            sum += (a.speed + fraction * (b.speed - a.speed)) * float(end - start);
            end = start;
        }
        meters = sum * 1e-6f;
        return true;
    }
};
