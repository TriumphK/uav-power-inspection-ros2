#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

#include "uav_core/formation.hpp"
#include "uav_core/random.hpp"
#include "uav_core/safety_filter.hpp"

using namespace uav_core;

// 三架、五架，每种队形两两之间都不能太近
TEST(Formation, SlotsApart)
{
    for (const auto& name : Formation::names())
    {
        for (int n = 1; n <= 6; ++n)
        {
            FormationShape shape;
            shape.name = name;
            shape.spacing = 3.0;
            auto slots = Formation::slots(shape, n);
            ASSERT_EQ(slots.size(), static_cast<size_t>(n));
            for (auto& s : slots)
            {
                if (std::isfinite(s.height))
                {
                    s.offset.z() = s.height - 22.0; // 编队在 22 m 高时
                }
            }
            for (int i = 0; i < n; ++i)
            {
                for (int j = 0; j < i; ++j)
                {
                    EXPECT_GT((slots[i].offset - slots[j].offset).norm(), 2.9) << name << " " << n;
                }
            }
        }
    }
}

// 环抱线路：两侧的都朝着线路看
TEST(Formation, BracketLooksInward)
{
    FormationShape shape;
    shape.name = "bracket";
    shape.look = 0.4;
    const auto slots = Formation::slots(shape, 5);
    int top = 0;
    for (const auto& s : slots)
    {
        if (std::isfinite(s.height))
        {
            ++top;
            continue;
        }
        EXPECT_LT(std::sin(s.yaw) * s.offset.y(), 0.0);
        EXPECT_NEAR(std::cos(s.yaw), std::sin(0.4), 1e-9); // 往前偏
    }
    EXPECT_EQ(top, 1);
}

// 谁去哪个位置：和穷举的最小代价一样
TEST(Formation, AssignmentIsOptimal)
{
    Random random(5);
    for (int t = 0; t < 300; ++t)
    {
        const int n = 1 + random.integer(6);
        std::vector<std::vector<double>> cost(n, std::vector<double>(n));
        for (auto& row : cost)
        {
            for (auto& c : row)
            {
                c = random.uniform(0.0, 10.0);
            }
        }
        const auto chosen = Formation::assign(cost);
        double got = 0.0, best = 1e9;
        for (int i = 0; i < n; ++i)
        {
            got += cost[i][chosen[i]];
        }
        std::vector<int> order(n);
        std::iota(order.begin(), order.end(), 0);
        do
        {
            double sum = 0.0;
            for (int i = 0; i < n; ++i)
            {
                sum += cost[i][order[i]];
            }
            best = std::min(best, sum);
        } while (std::next_permutation(order.begin(), order.end()));
        EXPECT_NEAR(got, best, 1e-9);
    }
}

namespace
{
// 几架当成有加速度限制的质点，各自往目标飞，返回两两之间最近的外廓距离
double swap_places(std::vector<Odom> s, const std::vector<Vec3>& goal, const std::vector<bool>& listens, bool& arrived)
{
    const SafetyFilter filter;
    const double dt = 0.02, radius = 0.4;
    double closest = 1e9;
    arrived = false;
    for (double t = 0.0; t < 60.0 && !arrived; t += dt)
    {
        std::vector<Vec3> command(s.size());
        arrived = true;
        for (size_t i = 0; i < s.size(); ++i)
        {
            std::vector<Neighbor> others;
            for (size_t j = 0; j < s.size(); ++j)
            {
                if (j != i)
                {
                    Neighbor n;
                    n.id = static_cast<int>(j);
                    n.stamp = t;
                    n.p = s[j].p;
                    n.v = s[j].v;
                    n.cooperative = listens[j];
                    others.push_back(n);
                }
            }
            const Vec3 want = limit_norm(Vec3(goal[i] - s[i].p), 3.0);
            command[i] = listens[i] ? filter.filter(s[i], radius, want, others, nullptr, t).v : want;
            arrived = arrived && (goal[i] - s[i].p).norm() < 0.3;
        }
        for (size_t i = 0; i < s.size(); ++i)
        {
            s[i].v += limit_norm(Vec3((command[i] - s[i].v) / 0.3), 4.0) * dt;
            s[i].p += s[i].v * dt;
            for (size_t j = 0; j < i; ++j)
            {
                closest = std::min(closest, (s[i].p - s[j].p).norm() - 2.0 * radius);
            }
        }
    }
    return closest;
}
} // namespace

// 五架站成一圈，互换到对面
TEST(Safety, SwapAcross)
{
    Random random(5);
    for (int t = 0; t < 40; ++t)
    {
        std::vector<Odom> s(5);
        std::vector<Vec3> goal(5);
        for (int i = 0; i < 5; ++i)
        {
            const double a = 2.0 * kPi * i / 5.0 + random.uniform(-0.1, 0.1);
            s[i].p = Vec3(8.0 * std::cos(a), 8.0 * std::sin(a), 5.0 + random.uniform(-0.3, 0.3));
            goal[i] = Vec3(-s[i].p.x(), -s[i].p.y(), 5.0);
        }
        bool arrived = false;
        EXPECT_GT(swap_places(s, goal, std::vector<bool>(5, true), arrived), 0.3);
        EXPECT_TRUE(arrived);
    }
}

// 对面那架不会让（人在遥控），也不能撞上
TEST(Safety, OtherDoesNotYield)
{
    std::vector<Odom> s(2);
    s[0].p = Vec3(-8.0, 0.05, 5.0);
    s[1].p = Vec3(8.0, 0.0, 5.0);
    bool arrived = false;
    EXPECT_GT(swap_places(s, {Vec3(8.0, 0.0, 5.0), Vec3(-8.0, 0.0, 5.0)}, {true, false}, arrived), 0.2);
}

// 失联的飞机还停在那里，要记着它
TEST(Safety, RemembersLostNeighbor)
{
    SafetyFilter filter;
    Neighbor n;
    n.stamp = 0.0;
    n.p = Vec3(3.0, 0.0, 5.0);
    Odom self;
    self.p = Vec3(0.0, 0.0, 5.0);
    const double later = filter.config.neighbor_age + 5.0;
    EXPECT_LT(filter.filter(self, 0.4, Vec3(4.0, 0.0, 0.0), {n}, nullptr, later).v.x(), 3.5);
    EXPECT_NEAR(filter.filter(self, 0.4, Vec3(4.0, 0.0, 0.0), {n}, nullptr, later + filter.config.lost_memory).v.x(),
                4.0, 0.5);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
