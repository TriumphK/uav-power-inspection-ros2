#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "uav_core/mlp_guidance.hpp"
#include "uav_rl_landing/exam.hpp"

/*
    比一比：手调的规则法、自动调过参数的规则法、训练出来的网络，做同一批题
    ---题目是训练、调参时都没有用过的。风 0 到 8 m/s，平台 0.2 到 1.5 m/s，走直线、绕圈、8 字、随便走
    ---ros2 run uav_rl_landing landing_exam 网络文件 [几道题]
*/
using namespace uav_rl_landing;
using uav_core::MlpGuidance;
using uav_core::RuleGuidance;

int main(int argc, char** argv)
{
    const int count = argc > 2 ? std::atoi(argv[2]) : 4000;
    const int threads = std::max(1U, std::thread::hardware_concurrency());
    std::vector<std::pair<std::string, std::function<std::shared_ptr<LandingGuidance>()>>> all;
    all.emplace_back("规则法，手调的参数", [] { return RuleGuidance::hand(); });
    all.emplace_back("规则法，自动调过参数", [] { return std::make_shared<RuleGuidance>(); });
    if (argc > 1)
    {
        const auto net = MlpGuidance::load(argv[1])->network;
        all.emplace_back("强化学习的网络", [net] { return std::make_shared<MlpGuidance>(net); });
    }
    struct Paper
    {
        const char* title;
        bool moving;
        double level;
    };
    const Paper papers[] = {{"固定的停机坪", false, 1.0},
                            {"会走的平台", true, 1.0},
                            {"会走的平台，比训练时更难：风到 11 m/s，平台到 2 m/s", true, 1.4}};
    for (const auto& p : papers)
    {
        std::printf("\n%s，每种 %d 道题\n\n", p.title, count);
        std::printf(
            "| 算法 | 落得好 | 停在坪上 | 用时 中位 / 95%% s | 偏边长的百分之几 中位 / 95%% | 碰到时相对平台的速度 "
            "95%% m/s | 平均拉起几次 |\n|---|---|---|---|---|---|---|\n");
        for (const auto& [name, make] : all)
        {
            const Score s = run_exam(count, 9000000, p.moving, threads, make, p.level);
            std::printf("| %s | %.2f%% | %.2f%% | %.1f / %.1f | %.1f / %.1f | %.2f | %.2f |\n", name.c_str(),
                        100.0 * s.good / s.count, 100.0 * s.landed / s.count, Score::at(s.time, 0.5),
                        Score::at(s.time, 0.95), 100.0 * Score::at(s.offset, 0.5), 100.0 * Score::at(s.offset, 0.95),
                        Score::at(s.slide, 0.95), s.climbs);
            std::fflush(stdout);
        }
    }
    std::printf(
        "\n落得好：停在坪上，偏离中心不到边长的 30%%，往下的速度不到 0.8 m/s，相对平台的水平速度不到 0.6 m/s，倾斜不到 "
        "15 度\n");
    return 0;
}
