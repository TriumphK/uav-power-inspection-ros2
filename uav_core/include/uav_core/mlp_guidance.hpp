#ifndef UAV_CORE__MLP_GUIDANCE_HPP_
#define UAV_CORE__MLP_GUIDANCE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "uav_core/landing_controller.hpp"
#include "uav_core/mlp.hpp"

/*
    用训练出来的网络决定怎么追平台、降多快，代替 RuleGuidance
    ---能不能降、要不要拉起来仍然由 LandingController 管
    ---训练在 uav_rl_landing，这里只有推理
*/
namespace uav_core
{
class MlpGuidance: public LandingGuidance
{
public:
    static constexpr int inputs = 14;
    static constexpr int outputs = 3;
    static constexpr double period = 0.06; // 多久决定一次 s

    MlpGuidance() = default;

    explicit MlpGuidance(const Mlp& net): network(net)
    {
    }

    static std::shared_ptr<MlpGuidance> load(const std::string& path)
    {
        const Mlp net = Mlp::load(path);
        if (net.sizes.empty() || net.sizes.front() != inputs || net.sizes.back() < outputs)
        {
            throw std::runtime_error("网络的输入输出和程序对不上：" + path);
        }
        return std::make_shared<MlpGuidance>(net);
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
            wait = period;
            last = action(network.forward(features(in, last)));
        }
        return last;
    }

    // 网络看到的 14 个数，都缩放到 1 左右
    static std::vector<double> features(const GuidanceInput& in, const Vec3& previous)
    {
        const double off = std::hypot(in.error.x(), in.error.y());
        const double near_scale = 1.0 / (0.3 + off); // 离得近时看得更细
        return {clamp(in.error.x() / 3.0, -2.0, 2.0),
                clamp(in.error.y() / 3.0, -2.0, 2.0),
                in.error.x() * near_scale,
                in.error.y() * near_scale,
                clamp(in.rate.x(), -3.0, 3.0),
                clamp(in.rate.y(), -3.0, 3.0),
                in.pad_v.x(),
                in.pad_v.y(),
                clamp(in.height / 2.0, -0.5, 2.0),
                in.climb,
                clamp(in.age / 0.5, 0.0, 2.0),
                in.may_descend ? 1.0 : 0.0,
                previous.x() / 2.0,
                previous.y() / 2.0};
    }

    static Vec3 action(const std::vector<double>& out)
    {
        return Vec3(3.0 * std::tanh(out[0]), 3.0 * std::tanh(out[1]), -0.25 + 0.95 * std::tanh(out[2]));
    }

    Mlp network;

private:
    double wait = 0.0;
    Vec3 last = Vec3::Zero();
};
} // namespace uav_core

#endif // UAV_CORE__MLP_GUIDANCE_HPP_
