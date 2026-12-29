#ifndef UAV_CORE__LANDING_TRIAL_HPP_
#define UAV_CORE__LANDING_TRIAL_HPP_

#include <memory>

#include "uav_core/fast_world.hpp"
#include "uav_core/uav_agent.hpp"

/*
    落一次停机坪的考试：平台怎么走、多快、风多大、标识多大都可以设
    ---比较规则法和强化学习、调参数、单元测试都用同一套题
*/
namespace uav_core
{
struct LandingCase
{
    uint64_t seed = 1;
    Airframe airframe = Airframe::x500();
    PlatformSim::Motion motion = PlatformSim::Motion::Still;
    double speed = 0.0;    // 平台速度 m/s
    double path_size = 6.0; // 走的圈多大 m
    double pad_size = 1.0;
    double deck = 0.0;     // 坪面离地多高 m
    double wind = 0.0;     // m/s
    double gust = 0.0;
    double start_range = 8.0; // 一开始离多远 m
    double telemetry_error = 0.5; // 平台自己报告的位置差多少 m
    double miss = 0.05;    // 标识漏检
    double latency = 0.09; // s
    // 飞控跟得快不快。PX4 默认的参数比内置飞控慢：速度环 1.8，姿态环 6.5
    double vel_gain = ControllerGains().vel_xy; // 1/s
    double att_gain = ControllerGains().att;    // 1/s

    // 随机出一道题。moving：平台走不走；level：0 到 1，越大越难
    static LandingCase sample(uint64_t seed, bool moving, double level = 1.0)
    {
        Random r(seed * 7919 + 13);
        LandingCase c;
        c.seed = seed;
        const bool small = r.chance(0.35);
        c.airframe = small ? Airframe::fast250() : Airframe::x500();
        c.pad_size = small ? r.uniform(0.6, 0.8) : r.uniform(0.9, 1.1);
        c.wind = r.uniform(0.0, 8.0) * level;
        c.gust = c.wind * r.uniform(0.1, 0.3);
        c.start_range = r.uniform(2.0, 12.0);
        c.miss = r.uniform(0.0, 0.25);
        c.latency = r.uniform(0.05, 0.14);
        c.telemetry_error = r.uniform(0.0, 1.0);
        if (moving)
        {
            const PlatformSim::Motion kinds[] = {PlatformSim::Motion::Line, PlatformSim::Motion::Circle,
                                                 PlatformSim::Motion::Eight, PlatformSim::Motion::Wander};
            c.motion = kinds[r.integer(4)];
            c.speed = r.uniform(0.2, 0.3 + 1.2 * level);
            c.path_size = c.motion == PlatformSim::Motion::Line ? r.uniform(8.0, 20.0) : r.uniform(2.0, 6.0);
            c.deck = r.uniform(0.3, 0.6);
        }
        c.vel_gain = r.uniform(1.6, 3.6);
        c.att_gain = r.uniform(6.0, 9.5);
        return c;
    }
};

struct LandingResult
{
    bool landed = false;   // 停在坪面上，电机停了
    bool good = false;     // 落得好：没偏出去、没砸、没拖着滑
    double offset = 1e9;   // 离坪面中心 m
    double sink = 0.0;     // 碰到时往下的速度 m/s
    double slide = 0.0;    // 碰到时和坪面的相对速度 m/s
    double tilt = 0.0;     // rad
    double time = 0.0;     // 从开始降落到停稳 s
    int climbs = 0;
};

inline LandingResult run_landing(const LandingCase& c, std::shared_ptr<LandingGuidance> guidance = nullptr,
                                 const LandingConfig& landing = LandingConfig(), double limit = 90.0)
{
    FastWorld w;
    w.random = Random(c.seed);
    const double a = w.random.uniform(0.0, 2.0 * kPi);
    w.wind.set(Vec3(c.wind * std::cos(a), c.wind * std::sin(a), 0.0), c.gust);
    w.camera.miss = c.miss;
    w.camera.latency = c.latency;
    PadInfo pad;
    pad.name = "P";
    pad.id = 5;
    pad.size = c.pad_size;
    pad.moving = c.motion != PlatformSim::Motion::Still;
    pad.p = Vec3(0.0, 0.0, c.deck);
    pad.yaw = w.random.uniform(-kPi, kPi);
    w.pads.push_back(pad);
    if (pad.moving)
    {
        PlatformSim m;
        m.start(c.motion, pad.p, pad.yaw, c.speed, c.path_size, w.random);
        w.platforms.push_back(m);
    }
    const double b = w.random.uniform(0.0, 2.0 * kPi);
    const Vec3 from(c.start_range * std::cos(b), c.start_range * std::sin(b), c.deck + w.random.uniform(3.0, 6.0));
    w.add_uav(c.airframe, Vec3(from.x(), from.y(), c.airframe.leg_height), w.random.uniform(-kPi, kPi));
    ControllerGains& gains = w.uavs[0].autopilot.flight_controller().gains;
    gains.vel_xy = c.vel_gain;
    gains.vel_i_xy = 0.25 * c.vel_gain;
    gains.att = c.att_gain;

    AgentConfig config;
    config.radius = c.airframe.radius;
    config.leg = c.airframe.leg_height;
    config.takeoff_height = from.z() - c.airframe.leg_height;
    config.takeoff_speed = 2.0;
    config.landing = landing;
    UavAgent agent(config);
    if (guidance)
    {
        agent.landing.guidance = guidance;
    }
    const double tb = w.random.uniform(0.0, 2.0 * kPi);
    const Vec3 wrong(c.telemetry_error * std::cos(tb), c.telemetry_error * std::sin(tb), 0.0);

    LandingResult out;
    double next = 0.0, begin = -1.0;
    bool asked = false;
    while (w.now < limit + 15.0)
    {
        if (w.now >= next)
        {
            next = w.now + 0.02 - 1e-9;
            PadInfo told = w.pads[0];
            told.p += pad.moving ? wrong : Vec3(0.2 * wrong); // 平台自己的定位有偏差
            agent.set_pad(told);
            for (const auto& o : w.observations(0))
            {
                agent.observe(o);
            }
            UavAgent::Input in;
            in.now = w.now;
            in.odom = w.odom(0);
            in.autopilot = w.uavs[0].autopilot.state(w.now);
            const auto step = agent.step(in);
            if (step.send)
            {
                w.uavs[0].setpoint = step.setpoint;
            }
            if (!asked && agent.mode() == UavMode::Landed)
            {
                AgentCommand t;
                t.type = AgentCommand::Type::Takeoff;
                asked = agent.command(t).empty();
            }
            else if (asked && begin < 0.0 && agent.mode() == UavMode::Hold)
            {
                AgentCommand t;
                t.type = AgentCommand::Type::Land;
                t.pad = "P";
                agent.command(t);
                begin = w.now;
                w.uavs[0].body.touch.done = false;
            }
            else if (begin > 0.0 && (agent.mode() == UavMode::Landed || w.now - begin > limit))
            {
                break;
            }
            else if (begin > 0.0 && agent.mode() != UavMode::Landing && agent.mode() != UavMode::Return)
            {
                break; // 放弃了
            }
        }
        w.step(0.004);
    }
    const auto& body = w.uavs[0].body;
    const Vec3 d = body.state.p - w.pads[0].p;
    out.offset = std::hypot(d.x(), d.y());
    out.time = begin > 0.0 ? w.now - begin : limit;
    out.climbs = agent.landing.climb_count();
    out.landed = agent.mode() == UavMode::Landed && body.on_deck() && std::abs(d.z() - c.airframe.leg_height) < 0.05;
    out.sink = body.touch.sink;
    out.slide = body.touch.slide;
    out.tilt = body.touch.tilt;
    out.good = out.landed && out.offset < 0.3 * c.pad_size && out.sink < 0.8 && out.slide < 0.6 && out.tilt < 0.26;
    return out;
}
} // namespace uav_core

#endif // UAV_CORE__LANDING_TRIAL_HPP_
