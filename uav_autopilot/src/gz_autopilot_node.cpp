#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "uav_autopilot/convert.hpp"
#include "uav_core/random.hpp"

using ros_gz_interfaces::msg::Float32Array;

/*
    接 Gazebo 里的内置飞控（uav_gz_plugins 的 AutopilotSystem），接口和 px4_autopilot_node 完全一样
    ---autopilot/setpoint 换成数组发给插件，插件的状态换成 autopilot/state
    ---定位取 Gazebo 的真值，再加上慢漂和噪声，像 RTK 或者里程计那样有一点误差
*/
class GzAutopilotNode: public rclcpp::Node
{
public:
    GzAutopilotNode(): Node("gz_autopilot_node")
    {
        name = this->declare_parameter("name", std::string("uav1"));
        position_noise = this->declare_parameter("position_noise", position_noise);
        velocity_noise = this->declare_parameter("velocity_noise", velocity_noise);
        random = uav_core::Random(std::hash<std::string>()(name));

        const auto fast = rclcpp::SensorDataQoS().keep_last(1);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", fast);
        state_pub_ = this->create_publisher<uav_interfaces::msg::AutopilotState>("autopilot/state", fast);
        gz_setpoint_pub_ = this->create_publisher<Float32Array>("gz/setpoint", 5);
        setpoint_sub_ = this->create_subscription<uav_interfaces::msg::Setpoint>(
            "autopilot/setpoint", fast,
            [this](const uav_interfaces::msg::Setpoint::ConstSharedPtr msg) { on_setpoint(*msg); });
        gz_state_sub_ = this->create_subscription<Float32Array>(
            "gz/state", 5, [this](const Float32Array::ConstSharedPtr msg) { on_state(*msg); });
        gz_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "gz/odom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odom(*msg); });
    }

private:
    void on_setpoint(const uav_interfaces::msg::Setpoint& m)
    {
        // 目标是按带误差的定位算的，换回 Gazebo 的真值坐标再发，插件里用的是真值
        Float32Array out;
        const auto add = [&out](double v) { out.data.push_back(static_cast<float>(v)); };
        add(m.arm ? 1.0 : 0.0);
        add(m.kill ? 1.0 : 0.0);
        add(m.position.x - drift.x());
        add(m.position.y - drift.y());
        add(m.position.z - drift.z());
        add(m.velocity.x);
        add(m.velocity.y);
        add(m.velocity.z);
        add(m.acceleration.x);
        add(m.acceleration.y);
        add(m.acceleration.z);
        add(m.yaw);
        add(m.yaw_rate);
        gz_setpoint_pub_->publish(out);
    }

    void on_state(const Float32Array& msg)
    {
        if (msg.data.size() < 4)
        {
            return;
        }
        uav_interfaces::msg::AutopilotState out;
        out.header.stamp = this->now();
        out.armed = msg.data[0] > 0.5F;
        out.offboard = msg.data[1] > 0.5F;
        out.landed = msg.data[2] > 0.5F;
        out.battery = msg.data[3];
        out.ready = located && out.battery > 0.02F;
        state_pub_->publish(out);
    }

    void on_odom(const nav_msgs::msg::Odometry& msg)
    {
        const double stamp = uav_autopilot::to_seconds(msg.header.stamp);
        const double dt = located ? uav_core::clamp(stamp - last_stamp, 0.0, 1.0) : 0.0;
        last_stamp = stamp;
        located = true;
        const double keep = std::exp(-dt / 8.0);
        for (int k = 0; k < 3; ++k)
        {
            drift[k] = keep * drift[k] + std::sqrt(1.0 - keep * keep) * random.gauss(position_noise);
        }
        nav_msgs::msg::Odometry out = msg;
        out.header.frame_id = "map";
        out.child_frame_id = name + "/base_link";
        out.pose.pose.position.x += drift.x();
        out.pose.pose.position.y += drift.y();
        out.pose.pose.position.z += drift.z();
        out.twist.twist.linear.x += random.gauss(velocity_noise);
        out.twist.twist.linear.y += random.gauss(velocity_noise);
        out.twist.twist.linear.z += random.gauss(velocity_noise);
        odom_pub_->publish(out);
    }

    std::string name;
    double position_noise = 0.02; // m
    double velocity_noise = 0.03; // m/s
    uav_core::Random random;
    uav_core::Vec3 drift = uav_core::Vec3::Zero();
    double last_stamp = 0.0;
    bool located = false;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<uav_interfaces::msg::AutopilotState>::SharedPtr state_pub_;
    rclcpp::Publisher<Float32Array>::SharedPtr gz_setpoint_pub_;
    rclcpp::Subscription<uav_interfaces::msg::Setpoint>::SharedPtr setpoint_sub_;
    rclcpp::Subscription<Float32Array>::SharedPtr gz_state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gz_odom_sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GzAutopilotNode>());
    rclcpp::shutdown();
    return 0;
}
