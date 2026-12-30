#ifndef UAV_CORE__LANDING_CONTROLLER_HPP_
#define UAV_CORE__LANDING_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "uav_core/landing_pad.hpp"
#include "uav_core/types.hpp"

/*
    落到停机坪上，固定的、会走的都行
    ---靠近 -> 找标识 -> 对准 -> 下降 -> 最后一段 -> 落稳上锁；偏了、看不见了就拉起来重新来
    ---怎么追、怎么降由 LandingGuidance 决定，可以换成强化学习的；什么时候能降、什么时候要拉起来写死在这里，
       不管用哪一种都越不过去
*/
namespace uav_core
{
enum class LandingPhase : uint8_t
{
    Approach = 0, // 飞到停机坪上方
    Search = 1,   // 看不到标识，换位置找
    Align = 2,    // 对准，跟上平台的速度
    Descend = 3,  // 边对准边下降
    Commit = 4,   // 最后一小段，一直降到碰到；碰到以后压住，等飞控确认落地
    Climb = 5,    // 偏了或者看不见了，拉起来
    Done = 6,
    Failed = 7
};

inline const char* landing_phase_name(LandingPhase p)
{
    static const char* names[] = {"APPROACH", "SEARCH", "ALIGN", "DESCEND", "COMMIT", "CLIMB", "DONE", "FAILED"};
    return names[static_cast<int>(p)];
}

struct LandingConfig
{
    double approach_height = 3.0; // 在坪面上方多高开始找标识 m
    double align_height = 1.8;    // 对准的高度 m
    double commit_height = 0.32;  // 脚架离坪面这么近时，不再等标识 m
    double touch_speed = 0.42;    // 碰到之前的速度 m/s
    double chase_speed = 3.0;     // 追平台最快多少，相对平台 m/s
    double cone = 0.14;           // 允许偏多少：cone + cone_slope * 高度 m
    double cone_slope = 0.16;
    double commit_error = 0.13; // 进入最后一段时，最多偏多少 m
    double commit_slide = 0.40; // 进入最后一段时，和平台的相对速度最大多少 m/s
    double blind_time = 1.0;    // 下降的时候多久看不到标识就拉起来 s
    double blind_low = 0.6;     // 同上，已经很低的时候。这时平台一转弯就算不准了
    double rise = 0.4;          // 到了最后一段的高度还没对准，先往上退多快 m/s
    double search_time = 25.0;  // 找多久算找不到 s
    int max_climb = 6;          // 拉起来几次还不行就放弃
    bool blind_ok = false;      // 找不到标识时，按坐标落（只对固定的）
};

// 追踪和下降的算法看到的东西，都是相对停机坪的
struct GuidanceInput
{
    Vec3 error = Vec3::Zero(); // 坪面中心 - 脚架底部；z 是负的高度
    Vec3 rate = Vec3::Zero();  // 平台速度 - 自己的速度
    Vec3 pad_v = Vec3::Zero();
    double height = 0.0; // 脚架离坪面 m
    double climb = 0.0;  // 自己往上的速度 m/s
    double age = 0.0;    // 多久没看到标识 s
    double sigma = 0.0;
    bool may_descend = false; // 对准了，允许下降
    double dt = 0.02;
};

// 返回相对平台的速度目标
class LandingGuidance
{
public:
    virtual ~LandingGuidance() = default;
    virtual void reset()
    {
    }
    virtual Vec3 velocity(const GuidanceInput& in) = 0;
};

// 规则法：水平方向按误差比例追，离得远限速；越偏降得越慢
// 默认的参数是 uav_rl_landing 的 tune_rule 自动调出来的，手调的那一组留在 hand() 里，用来比较
class RuleGuidance: public LandingGuidance
{
public:
    double gain = 1.61;        // 1/s
    double damping = 0.18;     // 相对速度的阻尼
    double speed = 3.1;        // m/s
    double descend = 1.3;      // m/s
    double touch = 0.26;       // m/s
    double slow_height = 0.34; // 这个高度以下慢慢减速 m
    double tolerance = 0.52;   // 偏多少就停止下降 m

    static std::shared_ptr<RuleGuidance> hand()
    {
        auto g = std::make_shared<RuleGuidance>();
        g->gain = 1.5;
        g->damping = 0.12;
        g->speed = 3.0;
        g->descend = 0.6;
        g->touch = 0.42;
        g->slow_height = 1.0;
        g->tolerance = 0.30;
        return g;
    }

    Vec3 velocity(const GuidanceInput& in) override
    {
        Vec3 v(gain * in.error.x() + damping * in.rate.x(), gain * in.error.y() + damping * in.rate.y(), 0.0);
        v = limit_norm(v, speed);
        if (in.may_descend)
        {
            const double off = std::hypot(in.error.x(), in.error.y());
            const double down = touch + (descend - touch) * clamp(in.height / slow_height, 0.0, 1.0);
            v.z() = -down * clamp(1.0 - off / (tolerance + 0.2 * in.height), 0.0, 1.0);
        }
        return v;
    }
};

class LandingController
{
public:
    explicit LandingController(const LandingConfig& c = LandingConfig()): config(c)
    {
        guidance = std::make_shared<RuleGuidance>();
    }

    LandingConfig config;
    std::shared_ptr<LandingGuidance> guidance;
    PadTracker tracker;

    void start(const PadInfo& target, double now)
    {
        pad = target;
        phase_now = LandingPhase::Approach;
        phase_start = now;
        search_start = -1.0;
        climbs = 0;
        good_since = -1.0;
        last_step = now;
        tracker.reset(pad.moving);
        guidance->reset();
    }

    // 平台报告了新的位置
    void update_pad(const PadInfo& p)
    {
        if (p.name == pad.name)
        {
            pad = p;
        }
    }

    void observe(const PadObservation& o)
    {
        if (o.id == pad.id)
        {
            tracker.update(o);
        }
    }

    LandingPhase phase() const
    {
        return phase_now;
    }

    const PadInfo& target() const
    {
        return pad;
    }

    int climb_count() const
    {
        return climbs;
    }

    // 到停机坪上方去的路上，水平方向还差多远
    double distance(const Odom& s, double now) const
    {
        const Vec3 p = pad_position(now);
        return std::hypot(p.x() - s.p.x(), p.y() - s.p.y());
    }

    Vec3 pad_position(double now) const
    {
        if (tracker.valid(now))
        {
            return tracker.predict(now);
        }
        return pad.moving && pad.stamp >= 0.0 ? Vec3(pad.p + pad.v * clamp(now - pad.stamp, 0.0, 2.0)) : pad.p;
    }

    Vec3 pad_velocity(double now) const
    {
        if (!pad.moving)
        {
            return Vec3::Zero();
        }
        return tracker.valid(now) ? tracker.velocity(now) : pad.v;
    }

    Vec3 pad_acceleration(double now) const
    {
        return pad.moving && tracker.valid(now) ? tracker.acceleration(now) : Vec3(Vec3::Zero());
    }

    // leg：机体原点离脚架底部多高
    Setpoint step(double now, const Odom& s, const AutopilotState& ap, double leg)
    {
        const double dt = clamp(now - last_step, 0.001, 0.2);
        last_step = now;
        Setpoint sp;
        sp.stamp = now;
        sp.arm = true;

        const Vec3 pad_p = pad_position(now), pad_v = pad_velocity(now);
        const double height = s.p.z() - leg - pad_p.z();
        const Vec3 off(pad_p.x() - s.p.x(), pad_p.y() - s.p.y(), 0.0);
        const Vec3 rate(pad_v.x() - s.v.x(), pad_v.y() - s.v.y(), 0.0);
        const double error = off.norm(), slide = rate.norm();
        const bool seen = tracker.fresh(now) || !pad.marker;
        const bool known = tracker.valid(now) || !pad.marker;
        sp.yaw = known ? near_yaw(s.yaw()) : s.yaw();

        if (ap.landed && (phase_now == LandingPhase::Commit || phase_now == LandingPhase::Descend) && height < 0.35)
        {
            go(LandingPhase::Done, now);
        }

        switch (phase_now)
        {
            case LandingPhase::Approach:
            {
                chase(sp, s, pad_p, pad_v, pad_p.z() + leg + config.approach_height);
                if (known)
                {
                    go(LandingPhase::Align, now);
                }
                else if (error < 1.2 && std::abs(height - config.approach_height) < 0.6 && now - phase_start > 1.0)
                {
                    if (near_since < 0.0)
                    {
                        near_since = now;
                    }
                    if (now - near_since > 2.0)
                    {
                        go(LandingPhase::Search, now);
                        search_start = now;
                    }
                }
                else
                {
                    near_since = -1.0;
                }
                break;
            }
            case LandingPhase::Search:
            {
                // 升高一点，绕着估计的位置一圈一圈往外找
                const double t = now - search_start;
                const double r = std::min(3.5, 0.25 * t), a = 0.9 * t;
                const Vec3 center = pad_p + Vec3(r * std::cos(a), r * std::sin(a), 0.0);
                chase(sp, s, center, pad_v, pad_p.z() + leg + config.approach_height + std::min(2.0, 0.3 * t));
                if (known)
                {
                    go(LandingPhase::Align, now);
                }
                else if (t > config.search_time)
                {
                    if (config.blind_ok && !pad.moving)
                    {
                        pad.marker = false; // 固定的坪，定位也信得过，就按坐标落
                        go(LandingPhase::Align, now);
                    }
                    else
                    {
                        go(LandingPhase::Failed, now);
                    }
                }
                break;
            }
            case LandingPhase::Align:
            {
                if (!known)
                {
                    lost(now);
                    break;
                }
                follow(sp, s, off, rate, pad_v, height, now, dt, false);
                sp.v.z() = clamp(1.2 * (config.align_height - height), -1.0, 1.0);
                const bool good =
                    seen && error < 0.6 * cone(height) + 0.05 && slide < 0.35 && height < config.align_height + 0.5;
                good_since = good ? (good_since < 0.0 ? now : good_since) : -1.0;
                if (good && now - good_since > 0.5)
                {
                    go(LandingPhase::Descend, now);
                }
                else if (now - phase_start > 30.0)
                {
                    climb(now);
                }
                break;
            }
            case LandingPhase::Descend:
            {
                follow(sp, s, off, rate, pad_v, height, now, dt, seen && error < cone(height));
                const bool low = height < config.commit_height + 0.15;
                if (!seen && tracker.age(now) > (low ? config.blind_low : config.blind_time))
                {
                    climb(now);
                }
                else if (!seen && !low)
                {
                    sp.v.z() = std::max(0.0, sp.v.z()); // 等一下，也许马上又看到了
                }
                else if (error > 1.8 * cone(height))
                {
                    climb(now);
                }
                else if (height < config.commit_height)
                {
                    if (error < config.commit_error && slide < config.commit_slide)
                    {
                        go(LandingPhase::Commit, now);
                    }
                    else
                    {
                        sp.v.z() = std::max(config.rise, sp.v.z());
                    }
                }
                break;
            }
            case LandingPhase::Commit:
            {
                follow(sp, s, off, rate, pad_v, height, now, dt, true);
                sp.v.z() = -config.touch_speed;
                // 让它降却降不动了，就是碰到了：压住，跟着平台走，等飞控确认落地
                const bool stuck = height < 0.15 && height > -0.08 && s.v.z() > -0.12 && now - phase_start > 0.2;
                touch_since = stuck ? (touch_since < 0.0 ? now : touch_since) : -1.0;
                if (stuck && now - touch_since > 0.08)
                {
                    sp.v = Vec3(pad_v.x(), pad_v.y(), -1.5);
                    sp.a = nan_vec();
                    sp.arm = false;
                }
                else if (height < -0.08)
                {
                    climb(now); // 比坪面还低，是从边上掉下去了
                }
                else if (height > config.commit_height + 0.35 || now - phase_start > 4.0 ||
                         (height > 0.12 && error > 2.0 * config.commit_error))
                {
                    climb(now);
                }
                break;
            }
            case LandingPhase::Climb:
            {
                follow(sp, s, off, rate, pad_v, height, now, dt, false);
                sp.v.z() = 1.0;
                if (height > config.align_height)
                {
                    if (climbs > config.max_climb)
                    {
                        go(LandingPhase::Failed, now);
                    }
                    else
                    {
                        go(known ? LandingPhase::Align : LandingPhase::Approach, now);
                    }
                }
                break;
            }
            case LandingPhase::Done:
                sp.arm = false;
                sp.v = Vec3(pad_v.x(), pad_v.y(), -0.5);
                sp.p = nan_vec();
                break;
            case LandingPhase::Failed:
                sp.v = Vec3::Zero();
                break;
        }
        return sp;
    }

private:
    double cone(double height) const
    {
        return config.cone + config.cone_slope * std::max(0.0, height);
    }

    // 标识是方的，转 90 度也一样对得齐，挑转得少的
    double near_yaw(double now_yaw) const
    {
        const double base = tracker.valid(last_step) ? tracker.yaw() : pad.yaw;
        const double k = std::round(wrap_angle(now_yaw - base) / (0.5 * kPi));
        return wrap_angle(base + k * 0.5 * kPi);
    }

    void chase(Setpoint& sp, const Odom& s, const Vec3& to, const Vec3& pad_v, double z) const
    {
        const Vec3 d(to.x() - s.p.x(), to.y() - s.p.y(), 0.0);
        const Vec3 v = pad_v + limit_norm(1.0 * d, config.chase_speed);
        sp.v = Vec3(v.x(), v.y(), clamp(1.0 * (z - s.p.z()), -1.5, 2.0));
    }

    void follow(Setpoint& sp, const Odom& s, const Vec3& off, const Vec3& rate, const Vec3& pad_v, double height,
                double now, double dt, bool may_descend)
    {
        GuidanceInput in;
        in.error = Vec3(off.x(), off.y(), -height);
        in.rate = rate;
        in.pad_v = pad_v;
        in.height = height;
        in.climb = s.v.z();
        in.age = pad.marker ? tracker.age(now) : 0.0;
        in.sigma = pad.marker ? tracker.sigma(now) : 0.05;
        in.may_descend = may_descend;
        in.dt = dt;
        const Vec3 v = guidance->velocity(in);
        sp.v = Vec3(pad_v.x() + v.x(), pad_v.y() + v.y(), may_descend ? std::min(0.5, v.z()) : 0.0);
        const Vec3 a = pad_acceleration(now);
        sp.a = Vec3(a.x(), a.y(), 0.0);
    }

    void go(LandingPhase p, double now)
    {
        phase_now = p;
        phase_start = now;
        near_since = -1.0;
        good_since = -1.0;
        touch_since = -1.0;
    }

    void climb(double now)
    {
        ++climbs;
        go(LandingPhase::Climb, now);
    }

    void lost(double now)
    {
        go(LandingPhase::Approach, now);
    }

    PadInfo pad;
    LandingPhase phase_now = LandingPhase::Done;
    double phase_start = 0.0;
    double search_start = -1.0;
    double near_since = -1.0;
    double good_since = -1.0;
    double touch_since = -1.0;
    double last_step = 0.0;
    int climbs = 0;
};
} // namespace uav_core

#endif // UAV_CORE__LANDING_CONTROLLER_HPP_
