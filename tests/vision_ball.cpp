#include "exchange_gate.hpp"
#include "vision.hpp"
#include <cassert>

constexpr uint32_t travel_us = 2'980'000U;
constexpr uint32_t lead_us = 350'000U;

static void check_pass(int sign)
{
    BallTracking ball{};
    ExchangeGate gate{};
    VisionFrame frame{};
    frame.status = 1;
    frame.dx = 0.224f;
    frame.age_ms = 60;
    frame.received_us = 500'000U;
    frame.image_time_us = UINT32_MAX - 730'000U;
    const float cruise = sign * 0.5f;
    const auto step = [&](float raw)
    {
        frame.image_time_us += 20'000U;
        frame.received_us += 20'000U;
        ++frame.sequence;
        const float ff = ball.update(frame, raw, 0.02f);
        assert(std::fabs(ff) <= 0.5f);
        const bool pass = ball.can_feed(frame.received_us, travel_us, lead_us);
        return gate.update(frame, frame.dx, pass);
    };

    // 第一程一直居中也不开。短暂假反向、减速到零再同向启动均不算端点。
    for (int i = 0; i < 40; ++i)
    {
        assert(step(cruise) == GatePosition::CLOSED);
    }
    assert(ball.steady && ball.direction == sign);
    assert(step(-cruise) == GatePosition::CLOSED);
    for (int i = 0; i < 40; ++i)
    {
        assert(step(i < 10 ? 0.0f : cruise) == GatePosition::CLOSED);
    }
    assert(!ball.turned && ball.steady);

    // 反向后速度有波动，按净位移确认。确认以前的居中时间不能计入 250 ms。
    for (int i = 0; i < 20 && !ball.turned; ++i)
    {
        assert(step(-cruise + (i % 2 ? 0.24f : -0.24f)) == GatePosition::CLOSED);
    }
    assert(ball.turned && ball.steady && ball.direction == -sign);
    assert(gate.center_start == frame.image_time_us);
    for (int i = 0; i < 12; ++i)
    {
        assert(step(-cruise) == GatePosition::CLOSED);
    }
    assert(step(-cruise) == GatePosition::FULL);

    // 孤立异常打断开门，不推迟本程截止时间。超时不能靠原方向再次开门。
    const auto endpoint = ball.turn_us;
    ball.interrupt();
    assert(step(-cruise) == GatePosition::CLOSED);
    for (int i = 0; i < 25; ++i)
    {
        step(-cruise);
    }
    assert(gate.position == GatePosition::FULL && ball.turn_us == endpoint);
    // 持续收包但有连续坏点。同向恢复要重新居中，不能把关门时限往后延。
    frame.received_us += 150'000U;
    frame.image_time_us += 150'000U;
    assert(step(-cruise) == GatePosition::CLOSED);
    for (int i = 0; i < 25; ++i)
    {
        step(-cruise);
    }
    assert(gate.position == GatePosition::FULL && ball.turn_us == endpoint);
    const auto deadline = endpoint + travel_us - lead_us;
    assert(ball.can_feed(deadline - 1, travel_us, lead_us));
    assert(!ball.can_feed(deadline, travel_us, lead_us));
    assert(!ball.can_feed(deadline, lead_us, lead_us));
    while (frame.received_us < deadline + 400'000U)
    {
        step(-cruise);
    }
    assert(gate.position == GatePosition::CLOSED && ball.turn_us == endpoint);
    for (int i = 0; i < 35; ++i)
    {
        step(cruise);
    }
    assert(ball.turn_us > endpoint && gate.position == GatePosition::FULL);
    // 长时间只收到丢码包，重新跟踪不能拿旧速度确认换向。
    frame.received_us += VisionFrame::max_frame_age_us;
    frame.image_time_us += VisionFrame::max_frame_age_us;
    assert(step(-cruise) == GatePosition::CLOSED);
    for (int i = 0; i < 25; ++i)
    {
        assert(step(-cruise) == GatePosition::CLOSED);
    }
    assert(!ball.turned && ball.direction == -sign);
}

static void check_estimator()
{
    VelocityHistory history{};
    PositionFilter filter{};
    TargetVelocityEstimator estimator{};
    BallTracking ball{};
    VisionFrame frame{};
    frame.status = 1;
    frame.dx = 0.224f;
    VisionControlConfig cfg{};
    cfg.uniform = true;
    // 车和框同向，编码器高估 8%，图像在中心两侧抖动 ±4 mm。
    for (int ms = 1; ms <= 450; ++ms)
    {
        history.push(ms * 1000, 0.54f);
        if (ms < 20 || ms % 10)
        {
            continue;
        }
        ++frame.sequence;
        frame.received_us = ms * 1000;
        frame.image_time_us = ms * 1000 - 3000;
        frame.dy = frame.sequence % 2 ? 0.004f : -0.004f;
        const bool ok = filter.update(frame, history, true);
        const float ff = estimator.update(filter, history, &ball);
        assert(ok == (frame.sequence > 1));
        assert(estimator.update(filter, history, &ball) == ff);
        assert(!estimator.reversal_pending && !ball.turned);
        if (ms >= 200)
        {
            assert(ball.steady && ff == 0.5f);
            assert(calculate_vision_velocity(frame, cfg, ff, 0.025f).left == ff);
        }
    }
    frame.dy = 0.08f;
    ++frame.sequence;
    frame.image_time_us += 10'000U;
    frame.received_us += 10'000U;
    history.push(455000, 0.54f);
    history.push(460000, 0.54f);
    assert(!filter.update(frame, history, true));
    estimator.update(filter, history, &ball);
    assert(!estimator.valid && !ball.steady && !ball.turned);
}

int main()
{
    check_pass(1);
    check_pass(-1);
    check_estimator();
}
