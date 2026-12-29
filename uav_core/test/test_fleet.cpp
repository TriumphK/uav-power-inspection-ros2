#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "uav_core/fleet_sim.hpp"

using namespace uav_core;

namespace
{
FleetSim make(int uavs, double wind, uint64_t seed)
{
    FleetSim s;
    s.world.random = Random(seed);
    s.world.wind.set(Vec3(wind, 0.3 * wind, 0.0), 0.2 * wind);
    for (int i = 0; i < uavs; ++i)
    {
        PadInfo p;
        p.name = "H" + std::to_string(i + 1);
        p.id = i + 1;
        p.p = Vec3(0.0, 3.0 * i - 1.5 * (uavs - 1), 0.0);
        s.world.pads.push_back(p);
        AgentConfig c;
        c.id = i + 1;
        s.add(Airframe::x500(), p.p + Vec3(0.0, 0.0, 0.24), 0.0, c);
        s.agents[i].set_home(p.name);
    }
    s.run(1.0);
    return s;
}

PathPoint at(double x, double y, double z)
{
    PathPoint p;
    p.p = Vec3(x, y, z);
    return p;
}

std::string order(FleetSim& s, FleetOrder::Type type, const std::string& pattern = "",
                  const std::vector<PathPoint>& path = {})
{
    FleetOrder o;
    o.type = type;
    o.pattern = pattern;
    o.path = path;
    return s.manager.order(o, s.world.now);
}

bool holding(const FleetSim& s)
{
    return s.reference().phase == FleetPhase::Holding;
}

int count(const FleetSim& s, UavMode mode)
{
    int n = 0;
    for (const auto& a : s.agents)
    {
        n += a.mode() == mode ? 1 : 0;
    }
    return n;
}
} // namespace

class Fleet: public ::testing::TestWithParam<int>
{
};

// 起飞、排队、走、一架脱队做任务再归队、换队形、返航降落
TEST_P(Fleet, WholeMission)
{
    const int n = GetParam();
    FleetSim s = make(n, 5.0, 7);
    ASSERT_EQ(order(s, FleetOrder::Type::Form, "vee"), "");
    ASSERT_TRUE(s.run_until([&] { return holding(s); }, 60.0));
    ASSERT_EQ(order(s, FleetOrder::Type::Move, "", {at(30, 0, 6), at(30, 25, 6), at(5, 25, 8)}), "");
    s.run(6.0);

    AgentTask task;
    PathPoint look = at(20, -15, 9);
    look.hold = 3.0;
    look.yaw = 1.57;
    task.points = {look};
    task.rejoin = true;
    ASSERT_EQ(s.agents[1].start_task(task), "");
    s.run(1.0);
    EXPECT_EQ(s.agents[1].mode(), UavMode::Task);
    EXPECT_EQ(count(s, UavMode::Formation), n - 1); // 别的接着走
    ASSERT_TRUE(s.run_until([&] { return s.agents[1].mode() == UavMode::Formation; }, 90.0));
    ASSERT_TRUE(s.run_until([&] { return s.reference().finished && holding(s); }, 90.0));
    for (const std::string name : {"line", "column", "cross"})
    {
        ASSERT_EQ(order(s, FleetOrder::Type::Pattern, name), "");
        s.run(1.0);
        ASSERT_TRUE(s.run_until([&] { return holding(s); }, 60.0)) << name;
    }
    ASSERT_EQ(order(s, FleetOrder::Type::Home), "");
    ASSERT_TRUE(s.run_until([&] { return count(s, UavMode::Landed) == n; }, 150.0));
    EXPECT_GT(s.closest, 0.2);
    for (int i = 0; i < n; ++i)
    {
        const Vec3 e = s.truth(i) - s.world.pads[i].p;
        EXPECT_LT(std::hypot(e.x(), e.y()), 0.2);
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, Fleet, ::testing::Values(3, 4, 5));

// 飞控没准备好：不起飞、不进编队，还要说出飞控给的原因
TEST(Agent, SaysWhyNotReady)
{
    UavAgent agent;
    UavAgent::Input in;
    in.now = in.odom.stamp = in.autopilot.stamp = 1.0;
    in.autopilot.message = "PX4 的飞行前检查没有通过";
    EXPECT_FALSE(agent.step(in).report.available);
    EXPECT_EQ(agent.mode(), UavMode::Landed);
    EXPECT_EQ(agent.message(), in.autopilot.message);
    AgentCommand c;
    c.type = AgentCommand::Type::Takeoff;
    EXPECT_EQ(agent.command(c), in.autopilot.message);
    in.now = 5.0; // 飞控的消息断了，以前说的原因不能再用
    agent.step(in);
    EXPECT_EQ(agent.mode(), UavMode::Offline);
    EXPECT_NE(agent.message(), in.autopilot.message);
    in.odom.stamp = in.autopilot.stamp = in.now;
    in.autopilot.ready = true;
    in.autopilot.message = "";
    EXPECT_TRUE(agent.step(in).report.available);
    EXPECT_EQ(agent.message(), "");
}

// 起飞时翻倒了：停桨；没有扶正不能再起飞
TEST(Agent, StopsWhenTippedOver)
{
    UavAgent agent;
    UavAgent::Input in;
    in.autopilot.ready = true;
    const auto step = [&](double t)
    {
        in.now = in.odom.stamp = in.autopilot.stamp = t;
        return agent.step(in);
    };
    step(1.0);
    AgentCommand c;
    c.type = AgentCommand::Type::Takeoff;
    ASSERT_EQ(agent.command(c), "");
    in.autopilot.armed = in.autopilot.offboard = true;
    in.autopilot.landed = false;
    EXPECT_FALSE(step(1.1).setpoint.kill);
    in.odom.q = Quat(Eigen::AngleAxisd(1.5, Vec3::UnitX()));
    EXPECT_FALSE(step(1.2).setpoint.kill); // 晃一下不算
    EXPECT_TRUE(step(1.6).setpoint.kill);
    in.autopilot.armed = in.autopilot.offboard = false;
    in.autopilot.landed = true;
    step(1.7);
    EXPECT_EQ(agent.mode(), UavMode::Landed);
    EXPECT_NE(agent.command(c), "");
    in.odom.q = Quat::Identity();
    step(1.8);
    EXPECT_EQ(agent.command(c), "");
}

// 任务里指定了朝向的点：转到位以后才开始算停留时间
TEST(Agent, TurnsBeforeHolding)
{
    FleetSim s = make(1, 0.0, 3);
    AgentCommand c;
    c.type = AgentCommand::Type::Takeoff;
    ASSERT_EQ(s.agents[0].command(c), "");
    ASSERT_TRUE(s.run_until([&] { return s.agents[0].mode() == UavMode::Hold; }, 30.0));
    AgentTask task;
    PathPoint p;
    p.p = s.truth(0);
    p.yaw = 3.0;
    p.hold = 1.0;
    task.points = {p};
    ASSERT_EQ(s.agents[0].start_task(task), "");
    ASSERT_TRUE(s.run_until([&] { return s.agents[0].path_holding(); }, 20.0));
    EXPECT_NEAR(std::abs(wrap_angle(s.world.uavs[0].body.state.yaw() - 3.0)), 0.0, 0.1);
}

// 电量低：自己返航，编队补上他的位置
TEST(Agent, GoesHomeOnLowBattery)
{
    FleetSim s = make(3, 2.0, 5);
    ASSERT_EQ(order(s, FleetOrder::Type::Form, "vee"), "");
    ASSERT_TRUE(s.run_until([&] { return holding(s); }, 60.0));
    s.world.uavs[2].autopilot.set_battery(0.2);
    ASSERT_TRUE(s.run_until([&] { return s.agents[2].mode() == UavMode::Landed; }, 90.0));
    EXPECT_EQ(count(s, UavMode::Formation), 2);
    EXPECT_LT((s.truth(2) - s.world.pads[2].p).head<2>().norm(), 0.2);
}

// 编队管理断了：原地等一会儿，再各自返航
TEST(Agent, ManagerLost)
{
    FleetSim s = make(3, 0.0, 6);
    ASSERT_EQ(order(s, FleetOrder::Type::Form, "vee"), "");
    ASSERT_TRUE(s.run_until([&] { return holding(s); }, 60.0));
    s.manager_alive = false;
    EXPECT_TRUE(s.run_until([&] { return count(s, UavMode::Landed) == 3; }, 180.0));
    EXPECT_GT(s.closest, 0.2);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
