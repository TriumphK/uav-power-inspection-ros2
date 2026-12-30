#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "uav_core/mlp_guidance.hpp"
#include "uav_rl_landing/exam.hpp"
#include "uav_rl_landing/network.hpp"

/*
    强化学习：怎么追会走的平台、降多快。PPO，不用显卡，两核电脑大约半小时
    ---先照着调好的规则法学一遍（模仿），再自己试、自己改
    ---每 0.06 s 决定一次。看得到的只有估计出来的相对位置、速度这些，和机载时一样，不偷看真值
    ---ros2 run uav_rl_landing train_landing 输出文件 [轮数]
*/
using namespace uav_rl_landing;
using uav_core::GuidanceInput;
using uav_core::MlpGuidance;
using uav_core::RuleGuidance;
using uav_core::Vec3;

namespace
{
constexpr int inputs = MlpGuidance::inputs, outputs = MlpGuidance::outputs;
constexpr float gamma_ = 0.998F, lambda_ = 0.95F, reward_scale = 0.1F;

struct Step
{
    std::array<float, inputs> x{};
    std::array<float, outputs> u{};
    float logp = 0.0F, value = 0.0F, reward = 0.0F;
    float advantage = 0.0F, target = 0.0F;
};

// 边飞边记：网络给出平均值，再加上一点随机，试试别的做法
class Explorer: public LandingGuidance
{
public:
    Explorer(const uav_core::Mlp& a, const uav_core::Mlp& c, double spread, uint64_t seed):
        actor(a),
        critic(c),
        sigma(spread),
        random(seed)
    {
    }

    void reset() override
    {
        wait = 0.0;
        last = Vec3::Zero();
    }

    Vec3 velocity(const GuidanceInput& in) override
    {
        wait -= in.dt;
        if (wait <= 0.0)
        {
            wait = MlpGuidance::period;
            const double off = std::hypot(in.error.x(), in.error.y());
            const double potential = -std::min(off, 4.0) - 0.7 * uav_core::clamp(in.height, 0.0, 3.0);
            if (!steps.empty())
            {
                // 每过一步扣一点时间；离得远多扣一点；越来越近就加分
                steps.back().reward += static_cast<float>(gamma_ * potential - before -
                                                          MlpGuidance::period * (1.0 + 0.5 * std::min(off, 1.5)));
            }
            before = potential;
            Step s;
            const auto x = MlpGuidance::features(in, last);
            const auto mean = actor.forward(x);
            std::vector<double> u(outputs);
            double logp = 0.0;
            for (int k = 0; k < outputs; ++k)
            {
                const double e = random.gauss(1.0);
                u[k] = mean[k] + sigma * e;
                logp -= 0.5 * e * e;
                s.u[k] = static_cast<float>(u[k]);
            }
            std::copy(x.begin(), x.end(), s.x.begin());
            s.logp = static_cast<float>(logp);
            s.value = static_cast<float>(critic.forward(x)[0]);
            const Vec3 next = MlpGuidance::action(u);
            s.reward -= static_cast<float>(0.015 * (next - last).squaredNorm()); // 不要来回猛拽
            last = next;
            steps.push_back(s);
        }
        return last;
    }

    std::vector<Step> steps;

private:
    const uav_core::Mlp& actor;
    const uav_core::Mlp& critic;
    double sigma;
    uav_core::Random random;
    double wait = 0.0;
    double before = 0.0;
    Vec3 last = Vec3::Zero();
};

// 规则法说该怎么做，换成网络该输出什么
std::array<float, outputs> label(const Vec3& v)
{
    const auto inverse = [](double y) { return static_cast<float>(std::atanh(uav_core::clamp(y, -0.97, 0.97))); };
    return {inverse(v.x() / 3.0), inverse(v.y() / 3.0), inverse((v.z() + 0.25) / 0.95)};
}

// 模仿：由网络（或者规则法）来飞，记下规则法在同样情况下会怎么做
class Student: public LandingGuidance
{
public:
    Student(const uav_core::Mlp& a, std::shared_ptr<RuleGuidance> t, bool lead, uint64_t seed):
        actor(a),
        teacher(std::move(t)),
        teacher_flies(lead),
        random(seed)
    {
    }

    void reset() override
    {
        wait = 0.0;
        last = Vec3::Zero();
    }

    Vec3 velocity(const GuidanceInput& in) override
    {
        wait -= in.dt;
        if (wait <= 0.0)
        {
            wait = MlpGuidance::period;
            const auto x = MlpGuidance::features(in, last);
            const auto want = label(teacher->velocity(in));
            Step s;
            std::copy(x.begin(), x.end(), s.x.begin());
            s.u = want;
            s.value = in.may_descend ? 1.0F : 0.0F; // 不许降的时候，竖直方向不学
            steps.push_back(s);
            std::vector<double> u = teacher_flies ? std::vector<double>(want.begin(), want.end()) : actor.forward(x);
            for (auto& k : u)
            {
                k += random.gauss(0.15);
            }
            last = MlpGuidance::action(u);
        }
        return last;
    }

    std::vector<Step> steps;

private:
    const uav_core::Mlp& actor;
    std::shared_ptr<RuleGuidance> teacher;
    bool teacher_flies;
    uav_core::Random random;
    double wait = 0.0;
    Vec3 last = Vec3::Zero();
};

// 落完以后的分
float final_reward(const LandingResult& r, const LandingCase& c)
{
    if (!r.landed)
    {
        return -10.0F;
    }
    const double cost = 8.0 * r.offset / c.pad_size + 3.0 * std::max(0.0, r.slide - 0.15) +
                        4.0 * std::max(0.0, r.sink - 0.5) + 4.0 * std::max(0.0, r.tilt - 0.12);
    return static_cast<float>((r.good ? 10.0 : 0.0) - cost);
}

// 和 tune_rule 一样的打分，挑最好的一版
double value_of(const uav_core::Mlp& net, uint64_t first, int count, int threads, Score* moving_score = nullptr)
{
    double total = 0.0;
    for (const bool moving : {true, false})
    {
        const int n = moving ? count * 3 / 4 : count / 4;
        const Score s = run_exam(n, first, moving, threads, [&] { return std::make_shared<MlpGuidance>(net); });
        total -= 60.0 * (n - s.good);
        for (size_t i = 0; i < s.time.size(); ++i)
        {
            total -= s.time[i] + 10.0 * s.offset[i] + 3.0 * s.slide[i];
        }
        if (moving && moving_score)
        {
            *moving_score = s;
        }
    }
    return total / count;
}

Matrix gather(const std::vector<Step>& steps, const std::vector<int>& order, size_t from, size_t to)
{
    Matrix x(inputs, static_cast<int>(to - from));
    for (size_t i = from; i < to; ++i)
    {
        x.col(static_cast<int>(i - from)) = Eigen::Map<const Eigen::Matrix<float, inputs, 1>>(steps[order[i]].x.data());
    }
    return x;
}
} // namespace

int main(int argc, char** argv)
{
    const std::string output = argc > 1 ? argv[1] : "landing.txt";
    const int rounds = argc > 2 ? std::atoi(argv[2]) : 600;
    const int threads = std::max(1U, std::thread::hardware_concurrency());
    uav_core::Random random(21);
    const auto start = std::chrono::steady_clock::now();
    const auto seconds = [&]
    { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };

    Network actor({inputs, 64, 64, outputs}, 1, 0.05), critic({inputs, 64, 64, 1}, 2, 0.1);
    std::vector<int> order;
    const auto shuffle = [&](size_t n)
    {
        order.resize(n);
        for (size_t i = 0; i < n; ++i)
        {
            order[i] = static_cast<int>(i);
        }
        for (size_t i = n; i > 1; --i)
        {
            std::swap(order[i - 1], order[random.integer(static_cast<int>(i))]);
        }
    };

    // ---------- 模仿调好的规则法 ----------
    std::vector<Step> lessons;
    for (int pass = 0; pass < 4; ++pass)
    {
        const auto net = actor.to_mlp();
        const int n = 600;
        std::vector<std::shared_ptr<Student>> students(n);
        parallel(n, threads,
                 [&](int i, int)
                 {
                     students[i] = std::make_shared<Student>(net, std::make_shared<RuleGuidance>(), pass == 0, 100 + i);
                     uav_core::run_landing(LandingCase::sample(1000000 + pass * 10000 + i, i % 4 != 0), students[i]);
                 });
        for (const auto& s : students)
        {
            lessons.insert(lessons.end(), s->steps.begin(), s->steps.end());
        }
        double loss = 0.0;
        for (int epoch = 0; epoch < 12; ++epoch)
        {
            shuffle(lessons.size());
            loss = 0.0;
            for (size_t a = 0; a + 512 <= order.size(); a += 512)
            {
                const Matrix out = actor.forward(gather(lessons, order, a, a + 512));
                Matrix error(outputs, 512);
                for (int i = 0; i < 512; ++i)
                {
                    const Step& s = lessons[order[a + i]];
                    for (int k = 0; k < outputs; ++k)
                    {
                        const float y = std::tanh(out(k, i)), t = std::tanh(s.u[k]);
                        const float w = k == 2 ? s.value : 1.0F;
                        error(k, i) = w * 2.0F * (y - t) * (1.0F - y * y) / 512.0F;
                        loss += w * (y - t) * (y - t) / static_cast<double>(order.size());
                    }
                }
                actor.backward(error, 1e-3F, 1.0F);
            }
        }
        std::printf("模仿 第 %d 遍 %zu 步，误差 %.4f，打分 %.3f，%.0f s\n", pass + 1, lessons.size(), loss,
                    value_of(actor.to_mlp(), 3000000, 1000, threads), seconds());
        std::fflush(stdout);
    }

    // ---------- PPO ----------
    double best = value_of(actor.to_mlp(), 3000000, 4000, threads);
    auto best_net = actor.to_mlp();
    std::printf("模仿以后 %.3f\n", best);
    std::vector<Step> steps;
    for (int round = 0; round < rounds; ++round)
    {
        const double progress = static_cast<double>(round) / rounds;
        const double sigma = std::exp(-1.4 - 1.3 * progress); // 越往后试得越少
        const float rate = static_cast<float>(3e-4 * (1.0 - 0.9 * progress));
        const double level = std::min(1.0, 0.5 + 1.0 * progress);
        const auto net = actor.to_mlp(), judge = critic.to_mlp();
        const int n = 400;
        std::vector<std::shared_ptr<Explorer>> flights(n);
        std::vector<int> good(n, 0);
        parallel(n, threads,
                 [&](int i, int)
                 {
                     const uint64_t seed = 10000000 + static_cast<uint64_t>(round) * n + i;
                     const auto c = LandingCase::sample(seed, i % 5 != 0, level);
                     flights[i] = std::make_shared<Explorer>(net, judge, sigma, seed);
                     const auto r = uav_core::run_landing(c, flights[i], uav_core::LandingConfig(), 45.0);
                     good[i] = r.good ? 1 : 0;
                     auto& s = flights[i]->steps;
                     if (s.empty())
                     {
                         return;
                     }
                     s.back().reward += final_reward(r, c);
                     float next = 0.0F, sum = 0.0F;
                     for (size_t k = s.size(); k-- > 0;)
                     {
                         const float delta = reward_scale * s[k].reward + gamma_ * next - s[k].value;
                         sum = delta + gamma_ * lambda_ * sum;
                         s[k].advantage = sum;
                         s[k].target = sum + s[k].value;
                         next = s[k].value;
                     }
                 });
        steps.clear();
        int ok = 0;
        for (int i = 0; i < n; ++i)
        {
            steps.insert(steps.end(), flights[i]->steps.begin(), flights[i]->steps.end());
            ok += good[i];
        }
        double m = 0.0, d = 0.0;
        for (const auto& s : steps)
        {
            m += s.advantage / static_cast<double>(steps.size());
        }
        for (const auto& s : steps)
        {
            d += (s.advantage - m) * (s.advantage - m) / static_cast<double>(steps.size());
        }
        for (auto& s : steps)
        {
            s.advantage = static_cast<float>((s.advantage - m) / (std::sqrt(d) + 1e-6));
        }
        // 一开始只训练评价网络，它还不准，不能让它把动作网络带偏
        const bool warm = round < 10;
        const int batch = 1024;
        double moved = 0.0;
        int updates = 0;
        for (int epoch = 0; epoch < 6 && moved < 0.02; ++epoch)
        {
            shuffle(steps.size());
            moved = 0.0;
            updates = 0;
            for (size_t a = 0; a + batch <= order.size(); a += batch)
            {
                const Matrix x = gather(steps, order, a, a + batch);
                const Matrix v = critic.forward(x);
                Matrix e(1, batch);
                for (int i = 0; i < batch; ++i)
                {
                    e(0, i) = 2.0F * (v(0, i) - steps[order[a + i]].target) / batch;
                }
                critic.backward(e, 1e-3F);
                if (warm)
                {
                    continue;
                }
                const Matrix mean = actor.forward(x);
                Matrix g(outputs, batch);
                const float is2 = static_cast<float>(1.0 / (sigma * sigma));
                for (int i = 0; i < batch; ++i)
                {
                    const Step& s = steps[order[a + i]];
                    float logp = 0.0F;
                    for (int k = 0; k < outputs; ++k)
                    {
                        const float q = s.u[k] - mean(k, i);
                        logp -= 0.5F * q * q * is2;
                    }
                    const float ratio = std::exp(uav_core::clamp(logp - s.logp, -5.0F, 5.0F));
                    moved += (ratio - 1.0F) - (logp - s.logp);
                    const bool clipped = (s.advantage > 0.0F && ratio > 1.2F) || (s.advantage < 0.0F && ratio < 0.8F);
                    for (int k = 0; k < outputs; ++k)
                    {
                        g(k, i) = clipped ? 0.0F : -s.advantage * ratio * (s.u[k] - mean(k, i)) * is2 / batch;
                    }
                }
                actor.backward(g, rate);
                updates += batch;
            }
            moved /= std::max(1, updates);
        }
        if ((round + 1) % 20 == 0 || round + 1 == rounds)
        {
            const auto now = actor.to_mlp();
            Score s;
            const double v = value_of(now, 3000000, 4000, threads, &s);
            if (v > best)
            {
                best = v;
                best_net = now;
                best_net.save(output, "降落：怎么追平台、降多快。uav_rl_landing/train_landing 训练");
            }
            std::printf(
                "第 %3d 轮 试飞落好 %3d/%d，打分 %.3f（最好 %.3f），会走的平台落好 %.1f%%，用时中位 %.1f s，%.0f s\n",
                round + 1, ok, n, v, best, 100.0 * s.good / s.count, Score::at(s.time, 0.5), seconds());
            std::fflush(stdout);
        }
    }
    best_net.save(output, "降落：怎么追平台、降多快。uav_rl_landing/train_landing 训练");
    std::printf("写了 %s\n", output.c_str());
    return 0;
}
