#include <gtest/gtest.h>

#include <cmath>

#include "uav_autopilot/px4_frames.hpp"

using uav_autopilot::Px4Frames;
using uav_core::kPi;
using uav_core::Quat;
using uav_core::Vec3;

namespace
{
void near(const Vec3& a, const Vec3& b, double e = 1e-9)
{
    EXPECT_NEAR((a - b).norm(), 0.0, e) << a.transpose() << " | " << b.transpose();
}
} // namespace

// map 的 x 朝正东：东 -> x，北 -> y，上 -> z
TEST(Px4Frames, EastIsX)
{
    const Px4Frames f(0.0);
    near(f.to_map(Vec3(0.0, 1.0, 0.0)), Vec3(1.0, 0.0, 0.0));
    near(f.to_map(Vec3(1.0, 0.0, 0.0)), Vec3(0.0, 1.0, 0.0));
    near(f.to_map(Vec3(0.0, 0.0, -2.0)), Vec3(0.0, 0.0, 2.0));
    EXPECT_NEAR(f.yaw_to_ned(0.0), 0.5 * kPi, 1e-9); // 朝东，PX4 里是 90 度
}

// 线路不是正东西走向：来回换算要还原
TEST(Px4Frames, RoundTrip)
{
    for (const double turn : {0.0, 0.7, -2.5})
    {
        const Px4Frames f(turn);
        const Vec3 p(3.0, -4.0, 5.0);
        near(f.to_map(f.to_ned(p)), p);
        for (const double yaw : {-3.0, -1.0, 0.0, 2.0})
        {
            EXPECT_NEAR(uav_core::wrap_angle(f.yaw_to_map(f.yaw_to_ned(yaw)) - yaw), 0.0, 1e-9);
        }
    }
}

// 姿态和航向、位置用的是同一套坐标
TEST(Px4Frames, AttitudeMatchesHeading)
{
    const Px4Frames f(0.4);
    for (const double heading : {-2.0, 0.0, 1.3})
    {
        const Quat ned(Eigen::AngleAxisd(heading, Vec3::UnitZ()));
        const Quat map = f.attitude_to_map(ned);
        EXPECT_NEAR(uav_core::wrap_angle(uav_core::yaw_of(map) - f.yaw_to_map(heading)), 0.0, 1e-9);
        // 机头方向的一米，两种算法结果相同
        near(map * Vec3::UnitX(), f.to_map(ned * Vec3::UnitX()));
        near(map * Vec3::UnitZ(), f.to_map(ned * Vec3(0.0, 0.0, -1.0)));
    }
}

// 低头往前飞：PX4 里俯仰是负的，这里机头朝下，推力往前倒
TEST(Px4Frames, PitchForward)
{
    const Px4Frames f(0.0);
    const Quat ned = Quat(Eigen::AngleAxisd(0.5 * kPi, Vec3::UnitZ())) * Quat(Eigen::AngleAxisd(-0.2, Vec3::UnitY()));
    const Vec3 up = f.attitude_to_map(ned) * Vec3::UnitZ();
    EXPECT_NEAR(up.x(), std::sin(0.2), 1e-9);
    EXPECT_NEAR(up.y(), 0.0, 1e-9);
}

// 只给一部分分量时，别的保持 NaN
TEST(Px4Frames, KeepsNan)
{
    const Vec3 ned = Px4Frames(0.3).to_ned(Vec3(1.0, 2.0, uav_core::nan_value()));
    EXPECT_TRUE(std::isfinite(ned.x()) && std::isfinite(ned.y()));
    EXPECT_TRUE(std::isnan(ned.z()));
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
