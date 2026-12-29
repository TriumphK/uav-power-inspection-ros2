#include <gtest/gtest.h>

#include <cmath>
#include <functional>

#include "uav_core/path_follower.hpp"
#include "uav_core/quad_sim.hpp"
#include "uav_core/simple_autopilot.hpp"

using namespace uav_core;

namespace
{
struct Flight
{
    explicit Flight(const Airframe& airframe, double wind_speed = 0.0): body(airframe), autopilot(airframe)
    {
        body.place(Vec3(0.0, 0.0, airframe.leg_height));
        wind.set(Vec3(wind_speed, 0.0, 0.0), 0.2 * wind_speed);
    }

    // target 每 0.02 s 给一次目标，返回 false 就不给（模拟机载电脑断了）
    void run(double seconds, const std::function<bool(double, Setpoint&)>& target)
    {
        const double until = now + seconds;
        while (now < until)
        {
            if (now >= next)
            {
                next = now + 0.02 - 1e-9;
                Setpoint s;
                s.stamp = now;
                s.arm = true;
                s.yaw = 0.0;
                if (target(now, s))
                {
                    setpoint = s;
                }
            }
            const auto speeds = autopilot.update(now, body.state, setpoint, dt);
            body.step(dt, speeds, wind.step(dt, random), Deck());
            now += dt;
        }
    }

    QuadSim body;
    SimpleAutopilot autopilot;
    Wind wind;
    Random random{3};
    Setpoint setpoint;
    double now = 0.0;
    double next = 0.0;
    double dt = 0.004;
};

bool hover(Setpoint& s, const Vec3& p)
{
    s.p = p;
    s.v = Vec3::Zero();
    return true;
}
} // namespace

class Control: public ::testing::TestWithParam<std::string>
{
};

TEST_P(Control, HoldsInWind)
{
    Flight f(Airframe::by_name(GetParam()), 6.0);
    f.run(6.0, [](double, Setpoint& s) { return hover(s, Vec3(0.0, 0.0, 3.0)); });
    double worst = 0.0;
    for (int i = 0; i < 100; ++i)
    {
        f.run(0.05, [](double, Setpoint& s) { return hover(s, Vec3(0.0, 0.0, 3.0)); });
        worst = std::max(worst, (f.body.state.p - Vec3(0.0, 0.0, 3.0)).norm());
    }
    EXPECT_LT(worst, 0.12);
}

TEST_P(Control, StepsWithoutMuchOvershoot)
{
    Flight f(Airframe::by_name(GetParam()));
    f.run(5.0, [](double, Setpoint& s) { return hover(s, Vec3(0.0, 0.0, 3.0)); });
    double over = 0.0;
    for (int i = 0; i < 100; ++i)
    {
        f.run(0.04, [](double, Setpoint& s) { return hover(s, Vec3(3.0, 0.0, 3.0)); });
        over = std::max(over, f.body.state.p.x() - 3.0);
    }
    EXPECT_LT(over, 0.2);
    EXPECT_NEAR(f.body.state.p.x(), 3.0, 0.05);
}

TEST_P(Control, LandsAndDisarms)
{
    Flight f(Airframe::by_name(GetParam()));
    f.run(5.0, [](double, Setpoint& s) { return hover(s, Vec3(0.0, 0.0, 2.0)); });
    f.run(8.0,
          [&f](double, Setpoint& s)
          {
              s.arm = !f.autopilot.state(f.now).landed;
              s.p = Vec3(0.0, 0.0, nan_value());
              s.v = Vec3(0.0, 0.0, -0.5);
              return true;
          });
    EXPECT_FALSE(f.autopilot.state(f.now).armed);
    EXPECT_LT(f.body.touch.sink, 0.8);
}

// 机载电脑断了：先悬停，再自己慢慢落下来
TEST_P(Control, SetpointLost)
{
    Flight f(Airframe::by_name(GetParam()));
    f.run(5.0, [](double, Setpoint& s) { return hover(s, Vec3(0.0, 0.0, 2.0)); });
    f.run(4.0, [](double, Setpoint&) { return false; });
    EXPECT_NEAR(f.body.state.p.z(), 2.0, 0.2);
    f.run(30.0, [](double, Setpoint&) { return false; });
    EXPECT_FALSE(f.autopilot.state(f.now).armed);
    EXPECT_LT(std::hypot(f.body.state.p.x(), f.body.state.p.y()), 0.5);
}

INSTANTIATE_TEST_SUITE_P(Airframes, Control, ::testing::Values("x500", "fast250"));

// 路径：经过每个航点，限速，停够时间，指定了朝向的要转到位才算到
TEST(Path, StopsAndTurns)
{
    PathPoint a, b, c;
    a.p = Vec3(10.0, 0.0, 3.0);
    b.p = Vec3(10.0, 8.0, 3.0);
    b.hold = 2.0;
    b.yaw = 1.0;
    c.p = Vec3(0.0, 8.0, 5.0);
    PathLimits limits;
    limits.speed = 3.0;
    PathFollower path;
    PathPoint start;
    path.set({start, a, b, c}, limits);
    double t = 0.0, arrived = -1.0, held = 0.0, fastest = 0.0;
    while (!path.finished() && t < 60.0)
    {
        const bool there = (path.position() - b.p).norm() < 0.01;
        if (there && arrived < 0.0)
        {
            arrived = t;
        }
        path.step(0.02, 1.0, !there || t > arrived + 1.5); // 到了以后 1.5 s 才转到位
        held += path.holding() ? 0.02 : 0.0;
        fastest = std::max(fastest, path.velocity().norm());
        t += 0.02;
    }
    EXPECT_TRUE(path.finished());
    EXPECT_NEAR(held, 2.0, 0.1);
    EXPECT_LE(fastest, 3.001);
    EXPECT_NEAR((path.position() - c.p).norm(), 0.0, 0.01);
    EXPECT_EQ(path.reached(), 4U);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
