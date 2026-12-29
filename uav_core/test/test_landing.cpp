#include <gtest/gtest.h>

#include <cmath>

#include "uav_core/landing_trial.hpp"

using namespace uav_core;

// 平台绕圈走，图像晚到 0.1 s，还丢帧：估计的位置、速度要跟得上
TEST(PadTracker, FollowsTurningPad)
{
    Random random(2);
    PadTracker tracker;
    tracker.reset(true);
    const double speed = 1.0, radius = 3.0;
    const auto place = [&](double t)
    { return Vec3(radius * std::sin(speed * t / radius), radius * (1.0 - std::cos(speed * t / radius)), 0.4); };
    const auto velocity = [&](double t)
    { return Vec3(speed * std::cos(speed * t / radius), speed * std::sin(speed * t / radius), 0.0); };
    double p_error = 0.0, v_error = 0.0;
    int n = 0;
    for (int k = 0; k < 300; ++k)
    {
        const double t = 0.05 * k;
        if (!random.chance(0.2))
        {
            PadObservation o;
            o.stamp = t - 0.1;
            o.p = place(t - 0.1) + Vec3(random.gauss(0.02), random.gauss(0.02), random.gauss(0.02));
            o.sigma = 0.02;
            tracker.update(o);
        }
        if (t > 3.0)
        {
            p_error += (tracker.predict(t) - place(t)).squaredNorm();
            v_error += (tracker.velocity(t) - velocity(t)).squaredNorm();
            ++n;
        }
    }
    EXPECT_LT(std::sqrt(p_error / n), 0.06);
    EXPECT_LT(std::sqrt(v_error / n), 0.20);
}

// 固定的停机坪：随机的风、标识大小、漏检
TEST(Landing, FixedPads)
{
    int good = 0;
    for (int i = 0; i < 40; ++i)
    {
        const auto c = LandingCase::sample(500 + i, false);
        const auto r = run_landing(c);
        good += r.good ? 1 : 0;
        EXPECT_TRUE(r.landed) << "seed " << 500 + i;
    }
    EXPECT_GE(good, 39);
}

// 会走的平台：直线、绕圈、8 字、随便走，最快 1.5 m/s
TEST(Landing, MovingPlatform)
{
    int good = 0, landed = 0;
    for (int i = 0; i < 60; ++i)
    {
        const auto r = run_landing(LandingCase::sample(500 + i, true));
        good += r.good ? 1 : 0;
        landed += r.landed ? 1 : 0;
    }
    EXPECT_GE(good, 55);
    EXPECT_GE(landed, 59);
}

// 标识的角和 apriltag 的约定一样：从左下角开始逆时针
TEST(Marker, Corners)
{
    const auto outer = MarkerLayout::tag(1.0, true), inner = MarkerLayout::tag(1.0, false);
    EXPECT_NEAR(outer.corners[1].x() - outer.corners[0].x(), 0.6, 1e-9);
    EXPECT_NEAR(inner.corners[1].x() - inner.corners[0].x(), 0.16, 1e-9);
    EXPECT_LT(outer.corners[0].y(), outer.corners[3].y());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
