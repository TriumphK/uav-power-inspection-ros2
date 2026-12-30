#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "uav_rl_landing/exam.hpp"

/*
    给规则法找一组最好的参数，和网络比的时候才公平
    ---交叉熵法：随机试一批参数，留下考得最好的几组，在它们附近再试，反复几轮
    ---ros2 run uav_rl_landing tune_rule [轮数] [每轮几组] [每组几道题]
*/
using namespace uav_rl_landing;
using uav_core::RuleGuidance;

namespace
{
constexpr int size = 7;
using Values = std::array<double, size>;
const char* const names[size] = {"gain", "damping", "speed", "descend", "touch", "slow_height", "tolerance"};
const Values low = {0.6, 0.0, 1.5, 0.3, 0.25, 0.3, 0.15}, high = {3.0, 0.6, 4.0, 1.4, 0.6, 1.8, 0.8};

std::shared_ptr<RuleGuidance> make(const Values& v)
{
    auto g = std::make_shared<RuleGuidance>();
    g->gain = v[0];
    g->damping = v[1];
    g->speed = v[2];
    g->descend = std::max(v[3], v[4]);
    g->touch = v[4];
    g->slow_height = v[5];
    g->tolerance = v[6];
    return g;
}

// 越大越好：没落好扣得最多，再看时间和偏差
double value(const Values& v, uint64_t first, int count, int threads)
{
    double total = 0.0;
    for (const bool moving : {true, false})
    {
        const int n = moving ? count * 3 / 4 : count / 4;
        const Score s = run_exam(n, first, moving, threads, [&] { return make(v); });
        double sum = -60.0 * (n - s.good);
        for (size_t i = 0; i < s.time.size(); ++i)
        {
            sum -= s.time[i] + 10.0 * s.offset[i] + 3.0 * s.slide[i];
        }
        total += sum;
    }
    return total / count;
}
} // namespace

int main(int argc, char** argv)
{
    const int rounds = argc > 1 ? std::atoi(argv[1]) : 14, group = argc > 2 ? std::atoi(argv[2]) : 32,
              count = argc > 3 ? std::atoi(argv[3]) : 300;
    const int threads = std::max(1U, std::thread::hardware_concurrency());
    uav_core::Random random(11);
    const RuleGuidance now;
    Values mean = {now.gain, now.damping, now.speed, now.descend, now.touch, now.slow_height, now.tolerance}, spread;
    for (int k = 0; k < size; ++k)
    {
        spread[k] = 0.25 * (high[k] - low[k]);
    }
    std::printf("现在的参数 %.3f\n", value(mean, 5000000, 2000, threads));
    for (int round = 0; round < rounds; ++round)
    {
        std::vector<std::pair<double, Values>> tried;
        const uint64_t first = 6000000 + static_cast<uint64_t>(round) * 100000; // 每一轮换一批题
        for (int i = 0; i < group; ++i)
        {
            Values v;
            for (int k = 0; k < size; ++k)
            {
                v[k] = i == 0 ? mean[k] : uav_core::clamp(mean[k] + random.gauss(spread[k]), low[k], high[k]);
            }
            tried.emplace_back(value(v, first, count, threads), v);
        }
        std::sort(tried.begin(), tried.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        const int keep = std::max(3, group / 5);
        for (int k = 0; k < size; ++k)
        {
            double m = 0.0, d = 0.0;
            for (int i = 0; i < keep; ++i)
            {
                m += tried[i].second[k] / keep;
            }
            for (int i = 0; i < keep; ++i)
            {
                d += (tried[i].second[k] - m) * (tried[i].second[k] - m) / keep;
            }
            mean[k] = m;
            spread[k] = std::sqrt(d) + 0.01 * (high[k] - low[k]);
        }
        std::printf("第 %2d 轮 最好 %.3f：", round + 1, tried[0].first);
        for (int k = 0; k < size; ++k)
        {
            std::printf(" %s %.3f", names[k], mean[k]);
        }
        std::printf("\n");
        std::fflush(stdout);
    }
    std::printf("调好以后 %.3f\n", value(mean, 5000000, 2000, threads));
    return 0;
}
