#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uav_autopilot/convert.hpp"
#include "uav_core/fast_world.hpp"
#include "uav_interfaces/msg/landing_pad.hpp"

using namespace std::chrono_literals;

/*
    顶上带停机坪的机器人：报告停机坪在哪里（/pads），再按 motion 走
    ---motion：still 不动，line 来回，circle 绕圈，eight 走 8 字，wander 随便走，external 听别人的 cmd_vel（遥控、导航）
       运行时可以改：ros2 param set /R1/platform_node motion circle
    ---换成真的机器人：里程计或者定位的话题接到 odom，cmd_vel 不用管，其他不变
*/
class PlatformNode: public rclcpp::Node
{
public:
    PlatformNode(): Node("platform_node")
    {
        pad.name = this->declare_parameter("pad_name", std::string("R1"));
        pad.id = static_cast<uint8_t>(this->declare_parameter("pad_id", 50));
        pad.size = static_cast<float>(this->declare_parameter("pad_size", 1.0));
        pad.moving = true;
        height = this->declare_parameter("pad_height", 0.45);
        noise = this->declare_parameter("position_noise", 0.03);
        this->declare_parameter("motion", std::string("still"));
        this->declare_parameter("speed", 0.6);
        this->declare_parameter("size", 3.0);

        pads_pub_ = this->create_publisher<uav_interfaces::msg::LandingPad>("/pads", rclcpp::SensorDataQoS());
        velocity_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 5);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odom(*msg); });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 50ms, std::bind(&PlatformNode::on_timer, this));
    }

private:
    void on_odom(const nav_msgs::msg::Odometry& msg)
    {
        state = uav_autopilot::to_odom(msg);
        located = true;
        const double stamp = uav_autopilot::to_seconds(msg.header.stamp);
        if (stamp - last_report < 0.095 && stamp >= last_report)
        {
            return;
        }
        // 平台自己报告的位置也有误差，慢慢地漂
        const double keep = std::exp(-(stamp - last_report) / 5.0);
        last_report = stamp;
        for (int k = 0; k < 2; ++k)
        {
            drift[k] = keep * drift[k] + std::sqrt(std::max(0.0, 1.0 - keep * keep)) * random.gauss(noise);
        }
        pad.header.stamp = msg.header.stamp;
        pad.header.frame_id = "map";
        pad.position.x = state.p.x() + drift.x();
        pad.position.y = state.p.y() + drift.y();
        pad.position.z = state.p.z() + height;
        uav_autopilot::from_vec(state.v, pad.velocity);
        pad.yaw = static_cast<float>(uav_core::yaw_of(state.q));
        pads_pub_->publish(pad);
    }

    void on_timer()
    {
        const std::string want = this->get_parameter("motion").as_string();
        if (!located || want == "external")
        {
            motion.clear();
            return;
        }
        const double want_speed = this->get_parameter("speed").as_double(),
                     want_size = this->get_parameter("size").as_double();
        if (want != motion || want_speed != speed || want_size != size)
        {
            motion = want;
            speed = want_speed;
            size = want_size;
            path.start(uav_core::PlatformSim::by_name(motion), state.p, uav_core::yaw_of(state.q), speed, size, random);
            RCLCPP_INFO(this->get_logger(), "%s: %s", pad.name.c_str(), motion.c_str());
        }
        path.pos = state.p;
        path.heading = uav_core::yaw_of(state.q);
        path.step(0.05, random);
        geometry_msgs::msg::Twist out;
        out.linear.x = path.forward_speed();
        out.angular.z = path.turn_speed();
        velocity_pub_->publish(out);
    }

    uav_interfaces::msg::LandingPad pad;
    double height = 0.45;
    double noise = 0.03;
    std::string motion;
    double speed = 0.0;
    double size = 0.0;
    bool located = false;
    double last_report = -1.0;
    uav_core::Vec3 drift = uav_core::Vec3::Zero();
    uav_core::Odom state;
    uav_core::PlatformSim path;
    uav_core::Random random{17};
    rclcpp::Publisher<uav_interfaces::msg::LandingPad>::SharedPtr pads_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlatformNode>());
    rclcpp::shutdown();
    return 0;
}
