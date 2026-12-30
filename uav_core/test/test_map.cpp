#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "uav_core/map_loader.hpp"
#include "uav_core/random.hpp"
#include "uav_core/world_map.hpp"

using namespace uav_core;

namespace
{
double length(const Vec3& a, const std::vector<Vec3>& way)
{
    double s = 0.0;
    Vec3 at = a;
    for (const auto& p : way)
    {
        s += (p - at).norm();
        at = p;
    }
    return s;
}

double least_margin(const WorldMap& m, const Vec3& a, const std::vector<Vec3>& way)
{
    double least = 1e9;
    Vec3 at = a;
    for (const auto& p : way)
    {
        const int n = 1 + static_cast<int>((p - at).norm() / 0.1);
        for (int i = 0; i <= n; ++i)
        {
            least = std::min(least, m.margin(at + (p - at) * i / n));
        }
        at = p;
    }
    return least;
}

// 一台停着的风机：三片叶片，一片朝正下方，后面是塔筒。机头朝 -x
WorldMap turbine()
{
    WorldMap m;
    m.weave = true;
    m.fence.lo = Vec3(-30.0, -80.0, 0.0);
    m.fence.hi = Vec3(150.0, 80.0, 118.0);
    const Vec3 hub(70.8, 0.0, 65.0);
    for (int i = 0; i < 3; ++i)
    {
        const double a = M_PI / 3.0 + 2.0 * M_PI * i / 3.0;
        Capsule c;
        c.a = hub;
        c.b = hub + 38.5 * Vec3(0.0, std::sin(a), std::cos(a));
        c.radius = 1.5;
        c.keep = 3.0;
        m.capsules.push_back(c);
    }
    Capsule t;
    t.a = Vec3(75.0, 0.0, 0.0);
    t.b = Vec3(75.0, 0.0, 65.0);
    t.radius = 2.0;
    t.keep = 3.0;
    m.capsules.push_back(t);
    return m;
}
} // namespace

// 室外的线路：直着过不去就从上面翻
TEST(Route, OverTheLine)
{
    WorldMap m;
    m.fence.lo = Vec3(-50.0, -50.0, 0.0);
    m.fence.hi = Vec3(50.0, 50.0, 80.0);
    Capsule c;
    c.a = Vec3(-50.0, 0.0, 20.0);
    c.b = Vec3(50.0, 0.0, 20.0);
    c.radius = 0.02;
    c.keep = 5.0;
    m.capsules.push_back(c);
    RoutePlanner r(&m);
    const Vec3 a(0.0, -10.0, 20.0), b(0.0, 10.0, 20.0);
    const auto way = r.route(a, b);
    ASSERT_EQ(way.size(), 3u);
    EXPECT_GT(way[0].z(), 25.0);
    EXPECT_GT(least_margin(m, a, way), 0.25);
    EXPECT_EQ(r.route(a, Vec3(20.0, -10.0, 20.0)).size(), 1u); // 没有东西挡着就直着飞
}

// 风机：叶片之间随便挑两点，都要找得到路，一路上离叶片、塔筒够远，不绕太远，算得也快
TEST(Route, ThroughTheBlades)
{
    const WorldMap m = turbine();
    RoutePlanner r(&m);
    r.extra = 0.75;
    Random rng(3);
    int tried = 0;
    double slowest = 0.0;
    while (tried < 60)
    {
        const auto pick = [&]() { return Vec3(rng.uniform(50.0, 92.0), rng.uniform(-40.0, 40.0), rng.uniform(25.0, 100.0)); };
        const Vec3 a = pick(), b = pick();
        if (m.margin(a) < 0.85 || m.margin(b) < 0.85)
        {
            continue;
        }
        ++tried;
        const auto start = std::chrono::steady_clock::now();
        const auto way = r.route(a, b);
        slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
        ASSERT_FALSE(way.empty()) << a.transpose() << " -> " << b.transpose();
        EXPECT_LT((way.back() - b).norm(), 1e-9);
        EXPECT_GT(least_margin(m, a, way), 0.70) << a.transpose() << " -> " << b.transpose();
        EXPECT_LT(length(a, way), 1.6 * (b - a).norm() + 25.0);
    }
    std::printf("slowest route: %.0f ms\n", 1000.0 * slowest);
    EXPECT_LT(slowest, 1.0);
}

// 从叶片旁边回停机坪：下面是叶片，不能直着往下
TEST(Route, HomeFromBehind)
{
    const WorldMap m = turbine();
    RoutePlanner r(&m);
    r.extra = 0.75;
    const Vec3 a(80.0, 15.0, 80.0), home(0.0, -4.0, 8.0);
    const auto way = r.route(a, home);
    ASSERT_FALSE(way.empty());
    EXPECT_GT(least_margin(m, a, way), 0.70);
    EXPECT_LT(length(a, way), 140.0);
}

// 储能站冒烟以后加的警戒范围：一根从地面到围栏顶上的大柱子，不能从上面过，要绕着走
TEST(Route, AroundTheDanger)
{
    WorldMap m;
    m.weave = true;
    m.fence.lo = Vec3(-32.0, -18.0, 0.0);
    m.fence.hi = Vec3(78.0, 62.0, 40.0);
    Capsule c;
    c.a = Vec3(56.0, 32.0, -20.0);
    c.b = Vec3(56.0, 32.0, 60.0);
    c.radius = 24.0;
    c.keep = 0.5;
    m.capsules.push_back(c);
    RoutePlanner r(&m);
    const Vec3 a(29.5, 38.5, 8.0), b(52.5, 1.5, 8.0);
    EXPECT_FALSE(m.clear(a, b, 0.0));
    const auto way = r.route(a, b);
    ASSERT_FALSE(way.empty());
    EXPECT_GT(least_margin(m, a, way), 0.2);
    EXPECT_LT(length(a, way), 1.5 * (b - a).norm());
}

// 飞行中换地图：文字读得进来，写得不对会报错，不会悄悄用一张空的
TEST(Map, Parse)
{
    const auto m = parse_world_map("indoor: false\nweave: true\nfence: [0, 0, 0, 10, 20, 30]\nceiling: 100\n"
                                   "capsules:\n- {a: [1, 2, 3], b: [4, 5, 6], r: 0.5, keep: 2.0, name: A}\n"
                                   "boxes:\n- {c: [5, 5, 1], h: [1, 1, 1], yaw: 0.3, keep: 1.0, name: B}\n");
    EXPECT_TRUE(m.weave);
    EXPECT_FALSE(m.indoor);
    ASSERT_EQ(m.capsules.size(), 1u);
    ASSERT_EQ(m.boxes.size(), 1u);
    EXPECT_DOUBLE_EQ(m.capsules[0].b.z(), 6.0);
    EXPECT_DOUBLE_EQ(m.fence.hi.z(), 30.0);
    EXPECT_FALSE(parse_world_map("indoor: true\nfence: [0, 0, 0, 1, 1, 1]\nceiling: 3\ncapsules: []\nboxes: []\n").weave);
    EXPECT_ANY_THROW(parse_world_map("fence: [0, 0]\n"));
}
