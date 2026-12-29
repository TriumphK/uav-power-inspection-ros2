#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "uav_autopilot/convert.hpp"
#include "uav_core/fast_world.hpp"
#include "uav_fleet/convert.hpp"

using namespace std::chrono_literals;

/*
    不用 Gazebo 的快速仿真：几架无人机、停机坪、会走的平台
    ---话题和接上 Gazebo 或者 PX4 时一样，上层的节点分不出来
    ---没有画面，相机拍不到东西；停机坪的标识按视角、高度、误差算出来
    ---同时发布 /clock，speed 可以比真的时间快
*/
class FastSimNode: public rclcpp::Node
{
public:
    FastSimNode(): Node("fast_sim_node")
    {
        const int count = static_cast<int>(this->declare_parameter("uavs", 3));
        const std::string model = this->declare_parameter("model", std::string("x500"));
        speed = this->declare_parameter("speed", 1.0);
        const double wind = this->declare_parameter("wind", 0.0);
        const double wind_yaw = this->declare_parameter("wind_yaw", 0.0);
        const double gust = this->declare_parameter("gust", 0.2 * wind);
        const std::string motion = this->declare_parameter("platform_motion", std::string("still"));
        const double platform_speed = this->declare_parameter("platform_speed", 0.6);
        const double platform_size = this->declare_parameter("platform_size", 5.0);
        const double battery = this->declare_parameter("battery", 1.0);
        world.random = uav_core::Random(static_cast<uint64_t>(this->declare_parameter("seed", 1)));
        world.wind.set(uav_core::Vec3(wind * std::cos(wind_yaw), wind * std::sin(wind_yaw), 0.0), gust);
        for (const auto& p : uav_fleet::load_pads(this->declare_parameter("site_file", std::string())))
        {
            world.pads.push_back(p);
            if (p.moving)
            {
                static const std::map<std::string, uav_core::PlatformSim::Motion> motions = {
                    {"still", uav_core::PlatformSim::Motion::Still},   {"line", uav_core::PlatformSim::Motion::Line},
                    {"circle", uav_core::PlatformSim::Motion::Circle}, {"eight", uav_core::PlatformSim::Motion::Eight},
                    {"wander", uav_core::PlatformSim::Motion::Wander}};
                uav_core::PlatformSim sim;
                sim.start(motions.count(motion) ? motions.at(motion) : uav_core::PlatformSim::Motion::Still, p.p, p.yaw,
                          platform_speed, platform_size, world.random);
                world.platforms.push_back(sim);
            }
        }
        const auto airframe = uav_core::Airframe::by_name(model);
        const auto fast = rclcpp::SensorDataQoS().keep_last(1);
        clock_pub_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
        pads_pub_ = this->create_publisher<uav_interfaces::msg::LandingPad>("/pads", rclcpp::SensorDataQoS());
        for (int i = 0; i < count; ++i)
        {
            const std::string name = "uav" + std::to_string(i + 1);
            uav_core::Vec3 at(0.0, 3.0 * i, 0.0);
            double yaw = 0.0;
            for (const auto& p : world.pads)
            {
                if (p.name == "H" + std::to_string(i + 1))
                {
                    at = p.p;
                    yaw = p.yaw;
                }
            }
            world.add_uav(airframe, at + uav_core::Vec3(0.0, 0.0, airframe.leg_height), yaw);
            world.uavs.back().autopilot.set_battery(battery);
            odom_pubs_.push_back(this->create_publisher<nav_msgs::msg::Odometry>("/" + name + "/odom", fast));
            state_pubs_.push_back(
                this->create_publisher<uav_interfaces::msg::AutopilotState>("/" + name + "/autopilot/state", fast));
            detection_pubs_.push_back(
                this->create_publisher<uav_interfaces::msg::PadDetection>("/" + name + "/pad_detection", rclcpp::SensorDataQoS()));
            truth_pubs_.push_back(this->create_publisher<nav_msgs::msg::Odometry>("/" + name + "/truth", fast));
            setpoint_subs_.push_back(this->create_subscription<uav_interfaces::msg::Setpoint>(
                "/" + name + "/autopilot/setpoint", fast,
                [this, i](const uav_interfaces::msg::Setpoint::ConstSharedPtr msg)
                {
                    world.uavs[i].setpoint = uav_autopilot::to_setpoint(*msg);
                    world.uavs[i].setpoint.stamp = world.now;
                }));
        }
        timer_ = this->create_wall_timer(5ms, std::bind(&FastSimNode::on_timer, this));
        RCLCPP_INFO(this->get_logger(), "%d %s, %zu pads, wind %.1f m/s, %.1f times real time.", count, model.c_str(),
                    world.pads.size(), wind, speed);
    }

private:
    void on_timer()
    {
        const auto wall = std::chrono::steady_clock::now();
        if (started)
        {
            debt += speed * std::chrono::duration<double>(wall - last_wall).count();
        }
        started = true;
        last_wall = wall;
        debt = std::min(debt, 0.2); // 电脑跟不上就慢下来，不一口气补
        while (debt >= step_size)
        {
            debt -= step_size;
            world.step(step_size);
            ++steps;
            if (steps % 2 == 0)
            {
                rosgraph_msgs::msg::Clock c;
                c.clock = uav_autopilot::to_stamp(world.now);
                clock_pub_->publish(c);
            }
            if (steps % 5 == 0)
            {
                publish();
            }
        }
    }

    void publish()
    {
        for (size_t i = 0; i < world.uavs.size(); ++i)
        {
            const std::string child = "uav" + std::to_string(i + 1) + "/base_link";
            odom_pubs_[i]->publish(uav_autopilot::from_odom(world.odom(i), "map", child));
            uav_core::Odom truth = world.uavs[i].body.state;
            truth.stamp = world.now;
            truth_pubs_[i]->publish(uav_autopilot::from_odom(truth, "map", child));
            state_pubs_[i]->publish(uav_autopilot::from_autopilot(world.uavs[i].autopilot.state(world.now)));
            for (const auto& o : world.observations(i))
            {
                uav_interfaces::msg::PadDetection d;
                d.header.stamp = uav_autopilot::to_stamp(o.stamp);
                d.header.frame_id = "map";
                d.id = static_cast<uint8_t>(o.id);
                uav_autopilot::from_vec(o.p, d.position);
                d.yaw = static_cast<float>(o.yaw);
                d.sigma = static_cast<float>(o.sigma);
                d.tags = static_cast<uint8_t>(o.tags);
                detection_pubs_[i]->publish(d);
            }
        }
        if (steps % 25 == 0)
        {
            for (const auto& p : world.pads)
            {
                if (!p.moving)
                {
                    continue;
                }
                uav_interfaces::msg::LandingPad m;
                m.header.stamp = uav_autopilot::to_stamp(world.now);
                m.header.frame_id = "map";
                m.name = p.name;
                m.id = static_cast<uint8_t>(p.id);
                m.moving = true;
                uav_autopilot::from_vec(p.p, m.position);
                uav_autopilot::from_vec(p.v, m.velocity);
                m.yaw = static_cast<float>(p.yaw);
                m.size = static_cast<float>(p.size);
                pads_pub_->publish(m);
            }
        }
    }

    static constexpr double step_size = 0.004;
    uav_core::FastWorld world;
    double speed = 1.0;
    double debt = 0.0;
    long steps = 0;
    bool started = false;
    std::chrono::steady_clock::time_point last_wall;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    rclcpp::Publisher<uav_interfaces::msg::LandingPad>::SharedPtr pads_pub_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr> odom_pubs_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr> truth_pubs_;
    std::vector<rclcpp::Publisher<uav_interfaces::msg::AutopilotState>::SharedPtr> state_pubs_;
    std::vector<rclcpp::Publisher<uav_interfaces::msg::PadDetection>::SharedPtr> detection_pubs_;
    std::vector<rclcpp::Subscription<uav_interfaces::msg::Setpoint>::SharedPtr> setpoint_subs_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FastSimNode>());
    rclcpp::shutdown();
    return 0;
}
