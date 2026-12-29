#ifndef UAV_RL_LANDING__EXAM_HPP_
#define UAV_RL_LANDING__EXAM_HPP_

#include <algorithm>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "uav_core/landing_trial.hpp"

/*
    考试：一批随机的题，统计落得好不好、用多久、偏多少
    ---题号决定一切随机的东西，同一个题号，规则法和网络考的是同一道题
*/
namespace uav_rl_landing
{
using uav_core::LandingCase;
using uav_core::LandingGuidance;
using uav_core::LandingResult;

struct Score
{
    int count = 0;
    int good = 0;
    int landed = 0;
    double climbs = 0.0;                           // 平均拉起来几次
    std::vector<double> time, offset, slide, sink; // 落下来的那些，从小到大；offset 是占边长的比例

    static double at(const std::vector<double>& v, double p)
    {
        return v.empty() ? 0.0 : v[static_cast<size_t>(p * static_cast<double>(v.size() - 1))];
    }
};

// 几个线程一起做 0 到 n - 1
inline void parallel(int n, int threads, const std::function<void(int, int)>& work)
{
    std::vector<std::thread> pool;
    for (int k = 0; k < threads; ++k)
    {
        pool.emplace_back(
            [=]
            {
                for (int i = k; i < n; i += threads)
                {
                    work(i, k);
                }
            });
    }
    for (auto& t : pool)
    {
        t.join();
    }
}

// make 返回这道题用的算法，每道题都要新的。level 越大，风越大、平台越快，1 是训练时最难的
inline Score run_exam(int n, uint64_t first, bool moving, int threads,
                      const std::function<std::shared_ptr<LandingGuidance>()>& make, double level = 1.0)
{
    std::vector<LandingResult> results(n);
    std::vector<double> sizes(n);
    parallel(n, threads,
             [&](int i, int)
             {
                 const auto c = LandingCase::sample(first + static_cast<uint64_t>(i), moving, level);
                 results[i] = uav_core::run_landing(c, make());
                 sizes[i] = c.pad_size;
             });
    Score s;
    s.count = n;
    for (int i = 0; i < n; ++i)
    {
        const auto& r = results[i];
        s.good += r.good ? 1 : 0;
        s.landed += r.landed ? 1 : 0;
        s.climbs += static_cast<double>(r.climbs) / n;
        if (r.landed)
        {
            s.time.push_back(r.time);
            s.offset.push_back(r.offset / sizes[i]);
            s.slide.push_back(r.slide);
            s.sink.push_back(r.sink);
        }
    }
    for (auto* v : {&s.time, &s.offset, &s.slide, &s.sink})
    {
        std::sort(v->begin(), v->end());
    }
    return s;
}
} // namespace uav_rl_landing

#endif // UAV_RL_LANDING__EXAM_HPP_
