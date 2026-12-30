#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <memory>
#include <string>

#include "uav_core/mlp_guidance.hpp"
#include "uav_rl_landing/exam.hpp"
#include "uav_rl_landing/network.hpp"

using namespace uav_rl_landing;
using uav_core::MlpGuidance;
using uav_core::RuleGuidance;

// 反向传播对不对：学一个简单的函数，误差要降下来
TEST(Network, Learns)
{
    Network net({2, 32, 32, 1}, 1, 0.1);
    Matrix x(2, 256), y(1, 256);
    uav_core::Random random(1);
    for (int i = 0; i < 256; ++i)
    {
        x(0, i) = static_cast<float>(random.uniform(-1.0, 1.0));
        x(1, i) = static_cast<float>(random.uniform(-1.0, 1.0));
        y(0, i) = std::sin(2.0F * x(0, i)) * x(1, i);
    }
    float loss = 0.0F;
    for (int k = 0; k < 1500; ++k)
    {
        const Matrix e = net.forward(x) - y;
        loss = e.squaredNorm() / 256.0F;
        net.backward(2.0F / 256.0F * e, 3e-3F, 10.0F);
    }
    EXPECT_LT(loss, 0.003F);
}

// 训练用的网络和机载用的小网络，算出来的要一样；存成文件再读回来也一样
TEST(Network, SameAsOnboard)
{
    Network net({4, 16, 8, 3}, 5, 0.5);
    const auto small = net.to_mlp();
    const std::string path = ::testing::TempDir() + "policy.txt";
    small.save(path, "test");
    const auto loaded = uav_core::Mlp::load(path);
    Matrix x(4, 1);
    x << 0.3F, -0.7F, 1.1F, 0.2F;
    const Matrix a = net.forward(x);
    const auto b = loaded.forward({0.3, -0.7, 1.1, 0.2});
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(a(i, 0), b[i], 1e-4);
    }
}

// 仓库里带的网络：落得要和规则法差不多好，不能更慢
TEST(Policy, GoodEnough)
{
    const auto net = MlpGuidance::load(std::string(POLICY_DIR) + "/landing.txt")->network;
    const Score rule = run_exam(300, 8000000, true, 2, [] { return std::make_shared<RuleGuidance>(); });
    const Score learned = run_exam(300, 8000000, true, 2, [&] { return std::make_shared<MlpGuidance>(net); });
    EXPECT_GE(learned.good, 288);
    EXPECT_GE(learned.good, rule.good - 6);
    EXPECT_LT(Score::at(learned.time, 0.5), Score::at(rule.time, 0.5) + 0.3);
    const Score still = run_exam(100, 8000000, false, 2, [&] { return std::make_shared<MlpGuidance>(net); });
    EXPECT_GE(still.good, 99);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
