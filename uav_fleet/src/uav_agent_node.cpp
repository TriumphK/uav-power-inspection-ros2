#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uav_core/map_loader.hpp"
#include "uav_core/mlp_guidance.hpp"
#include "uav_core/uav_agent.hpp"
#include "uav_fleet/convert.hpp"
#include "uav_interfaces/action/fly_path.hpp"
#include "uav_interfaces/srv/uav_command.hpp"

using namespace std::chrono_literals;
using uav_interfaces::action::FlyPath;
using uav_interfaces::srv::UavCommand;
using GoalHandle = rclcpp_action::ServerGoalHandle<FlyPath>;

/*
    单机状态机，每架无人机一个，跑在它自己的机载电脑上
    ---听编队的目标，也听单独的命令（command 服务）和任务（fly_path 动作）
    ---算出来的目标先避碰，再发给飞控（autopilot/setpoint）
    ---障碍物会变的地方（风机叶片停在哪里，到了跟前才看得准），飞行中发 /site/map 换一张新地图
    ---算法在 uav_core/uav_agent.hpp，这里只收发消息
*/
class UavAgentNode: public rclcpp::Node
{
public:
    UavAgentNode(): Node("uav_agent_node")
    {
        uav_core::AgentConfig c;
        c.id = static_cast<int>(this->declare_parameter("id", 1));
        name = this->declare_parameter("name", std::string("uav") + std::to_string(c.id));
        c.radius = this->declare_parameter("radius", c.radius);
        c.leg = this->declare_parameter("leg_height", c.leg);
        c.takeoff_height = this->declare_parameter("takeoff_height", c.takeoff_height);
        c.takeoff_speed = this->declare_parameter("takeoff_speed", c.takeoff_speed);
        c.fly_speed = this->declare_parameter("fly_speed", c.fly_speed);
        c.fly_acc = this->declare_parameter("fly_acc", c.fly_acc);
        c.catch_speed = this->declare_parameter("catch_speed", c.catch_speed);
        c.return_height = this->declare_parameter("return_height", c.return_height);
        c.return_step = this->declare_parameter("return_step", c.return_step);
        c.battery_return = this->declare_parameter("battery_return", c.battery_return);
        c.battery_land = this->declare_parameter("battery_land", c.battery_land);
        c.battery_join = this->declare_parameter("battery_join", c.battery_join);
        c.reference_lost = this->declare_parameter("reference_lost", c.reference_lost);
        c.gain = this->declare_parameter("position_gain", c.gain);
        c.route_margin = this->declare_parameter("route_margin", c.route_margin);
        c.safety.gap = this->declare_parameter("safety.gap", c.safety.gap);
        c.safety.vertical = this->declare_parameter("safety.vertical", c.safety.vertical);
        c.safety.brake = this->declare_parameter("safety.brake", c.safety.brake);
        c.safety.max_xy = this->declare_parameter("safety.max_speed", c.safety.max_xy);
        c.landing.approach_height = this->declare_parameter("landing.approach_height", c.landing.approach_height);
        c.landing.align_height = this->declare_parameter("landing.align_height", c.landing.align_height);
        c.landing.search_time = this->declare_parameter("landing.search_time", c.landing.search_time);
        c.landing.blind_ok = this->declare_parameter("landing.blind_ok", c.landing.blind_ok);
        agent = std::make_unique<uav_core::UavAgent>(c);
        publish_tf = this->declare_parameter("publish_tf", true);

        const std::string map_file = this->declare_parameter("map_file", std::string());
        if (!map_file.empty())
        {
            map = std::make_unique<uav_core::WorldMap>(uav_core::load_world_map(map_file));
            agent->map = map.get();
            RCLCPP_INFO(this->get_logger(), "Obstacle map: %zu lines, %zu boxes, %s.", map->capsules.size(),
                        map->boxes.size(), map->indoor ? "indoor" : "outdoor");
        }
        if (map)
        {
            map_sub_ = this->create_subscription<std_msgs::msg::String>(
                "/site/map", rclcpp::QoS(1).transient_local(),
                [this](const std_msgs::msg::String::ConstSharedPtr msg) { on_map(msg->data); });
        }
        const std::string site_file = this->declare_parameter("site_file", std::string());
        if (!site_file.empty())
        {
            for (const auto& p : uav_fleet::load_pads(site_file))
            {
                agent->set_pad(p);
            }
        }
        agent->set_home(this->declare_parameter("home_pad", std::string("H") + std::to_string(c.id)));
        const std::string policy = this->declare_parameter("landing.policy_file", std::string());
        if (!policy.empty())
        {
            agent->landing.guidance = uav_core::MlpGuidance::load(policy);
            RCLCPP_INFO(this->get_logger(), "Landing guidance: network %s.", policy.c_str());
        }

        const auto fast = rclcpp::SensorDataQoS().keep_last(1);
        const auto shared = rclcpp::SensorDataQoS().keep_last(20);
        setpoint_pub_ = this->create_publisher<uav_interfaces::msg::Setpoint>("autopilot/setpoint", fast);
        state_pub_ = this->create_publisher<uav_interfaces::msg::UavState>("/fleet/states", shared);
        tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", fast, [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odom(*msg); });
        autopilot_sub_ = this->create_subscription<uav_interfaces::msg::AutopilotState>(
            "autopilot/state", fast, [this](const uav_interfaces::msg::AutopilotState::ConstSharedPtr msg)
            { input.autopilot = uav_autopilot::to_autopilot(*msg); });
        reference_sub_ = this->create_subscription<uav_interfaces::msg::FormationReference>(
            "/fleet/reference", fast,
            [this](const uav_interfaces::msg::FormationReference::ConstSharedPtr msg)
            {
                reference = uav_fleet::to_reference(*msg);
                input.reference = &reference;
            });
        states_sub_ = this->create_subscription<uav_interfaces::msg::UavState>(
            "/fleet/states", shared,
            [this](const uav_interfaces::msg::UavState::ConstSharedPtr msg) { on_neighbor(*msg); });
        pad_sub_ = this->create_subscription<uav_interfaces::msg::LandingPad>(
            "/pads", shared, [this](const uav_interfaces::msg::LandingPad::ConstSharedPtr msg)
            { agent->set_pad(uav_fleet::to_pad(*msg)); });
        detection_sub_ = this->create_subscription<uav_interfaces::msg::PadDetection>(
            "pad_detection", rclcpp::SensorDataQoS(),
            [this](const uav_interfaces::msg::PadDetection::ConstSharedPtr msg)
            { agent->observe(uav_fleet::to_observation(*msg)); });
        command_srv_ = this->create_service<UavCommand>(
            "command", [this](const UavCommand::Request::SharedPtr request, UavCommand::Response::SharedPtr response)
            { on_command(*request, *response); });
        path_server_ = rclcpp_action::create_server<FlyPath>(
            this, "fly_path",
            [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const FlyPath::Goal> goal)
            {
                return goal->waypoints.empty() ? rclcpp_action::GoalResponse::REJECT
                                               : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](const std::shared_ptr<GoalHandle> handle) { on_goal(handle); });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 20ms, std::bind(&UavAgentNode::on_timer, this));
        RCLCPP_INFO(this->get_logger(), "%s is ready.", name.c_str());
    }

private:
    void on_map(const std::string& text)
    {
        try
        {
            auto next = std::make_unique<uav_core::WorldMap>(uav_core::parse_world_map(text));
            agent->map = next.get();
            map = std::move(next);
            RCLCPP_INFO(this->get_logger(), "%s: new obstacle map, %zu lines, %zu boxes.", name.c_str(),
                        map->capsules.size(), map->boxes.size());
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "The new obstacle map is not used: %s", e.what());
        }
    }

    void on_odom(const nav_msgs::msg::Odometry& msg)
    {
        input.odom = uav_autopilot::to_odom(msg);
        if (publish_tf)
        {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = msg.header.stamp;
            t.header.frame_id = "map";
            t.child_frame_id = name + "/base_link";
            uav_autopilot::from_vec(input.odom.p, t.transform.translation);
            t.transform.rotation = msg.pose.pose.orientation;
            tf_pub_->sendTransform(t);
        }
    }

    void on_neighbor(const uav_interfaces::msg::UavState& msg)
    {
        if (msg.id == agent->config.id)
        {
            return;
        }
        if (msg.mode == uav_interfaces::msg::UavState::LANDED || msg.mode == uav_interfaces::msg::UavState::OFFLINE)
        {
            neighbors.erase(msg.id); // 停在地上的不用让
            return;
        }
        uav_core::Neighbor n;
        n.id = msg.id;
        n.stamp = uav_fleet::to_seconds(msg.header.stamp);
        n.p = uav_fleet::to_vec(msg.position);
        n.v = uav_fleet::to_vec(msg.velocity);
        n.radius = msg.radius;
        neighbors[msg.id] = n;
    }

    void on_command(const UavCommand::Request& request, UavCommand::Response& response)
    {
        uav_core::AgentCommand c;
        if (request.command < UavCommand::Request::TAKEOFF || request.command > UavCommand::Request::KILL)
        {
            response.message = "不认识的命令";
            return;
        }
        c.type = static_cast<uav_core::AgentCommand::Type>(request.command);
        c.p = uav_fleet::to_vec(request.position);
        c.yaw = request.yaw;
        c.speed = request.speed;
        c.height = request.height;
        c.pad = request.pad;
        response.message = agent->command(c);
        response.success = response.message.empty();
        if (response.success)
        {
            finish_goal(false, "收到新的命令");
        }
        RCLCPP_INFO(this->get_logger(), "%s command %d: %s", name.c_str(), request.command,
                    response.success ? "ok" : response.message.c_str());
    }

    void on_goal(const std::shared_ptr<GoalHandle>& handle)
    {
        finish_goal(false, "收到新的任务");
        uav_core::AgentTask t;
        for (const auto& w : handle->get_goal()->waypoints)
        {
            t.points.push_back(uav_fleet::to_point(w));
        }
        t.speed = handle->get_goal()->speed;
        t.rejoin = handle->get_goal()->rejoin;
        t.plan = !handle->get_goal()->direct;
        const std::string why = agent->start_task(t);
        if (!why.empty())
        {
            auto result = std::make_shared<FlyPath::Result>();
            result->message = why;
            handle->abort(result);
            RCLCPP_WARN(this->get_logger(), "%s cannot take the task: %s", name.c_str(), why.c_str());
            return;
        }
        goal = handle;
        RCLCPP_INFO(this->get_logger(), "%s leaves for a task with %zu points.", name.c_str(), t.points.size());
    }

    void finish_goal(bool success, const std::string& message)
    {
        if (!goal)
        {
            return;
        }
        auto result = std::make_shared<FlyPath::Result>();
        result->success = success;
        result->message = message;
        const auto handle = goal;
        goal.reset();
        if (handle->is_canceling())
        {
            handle->canceled(result);
        }
        else if (success)
        {
            handle->succeed(result);
        }
        else if (handle->is_active())
        {
            handle->abort(result);
        }
    }

    void on_timer()
    {
        input.now = this->now().seconds();
        nearby.clear();
        for (const auto& [id, n] : neighbors)
        {
            nearby.push_back(n);
        }
        input.neighbors = &nearby;
        const auto mode_before = agent->mode();
        const auto out = agent->step(input);
        if (out.send)
        {
            setpoint_pub_->publish(uav_autopilot::from_setpoint(out.setpoint));
        }
        if (agent->mode() != mode_before)
        {
            RCLCPP_INFO(this->get_logger(), "%s: %s -> %s  %s", name.c_str(), uav_core::mode_name(mode_before),
                        uav_core::mode_name(agent->mode()), agent->message().c_str());
        }
        if (++count % 2 == 0)
        {
            auto msg = uav_fleet::from_report(out.report);
            msg.independent = agent->is_independent();
            msg.avoiding = out.avoiding;
            msg.closest = static_cast<float>(std::min(out.closest, 999.0));
            msg.message = agent->message();
            msg.landing_phase = static_cast<uint8_t>(agent->landing.phase());
            state_pub_->publish(msg);
        }
        serve_goal();
    }

    void serve_goal()
    {
        if (!goal)
        {
            return;
        }
        const bool busy = agent->mode() == uav_core::UavMode::Task;
        if (goal->is_canceling())
        {
            agent->cancel_task();
            finish_goal(false, "取消了");
        }
        else if (!busy)
        {
            finish_goal(agent->task_done(), agent->message());
        }
        else if (count % 10 == 0)
        {
            auto feedback = std::make_shared<FlyPath::Feedback>();
            feedback->reached = static_cast<uint32_t>(agent->path_reached());
            feedback->holding = agent->path_holding();
            feedback->remaining = static_cast<float>(agent->path_remaining());
            goal->publish_feedback(feedback);
        }
    }

    std::string name;
    bool publish_tf = true;
    std::unique_ptr<uav_core::UavAgent> agent;
    std::unique_ptr<uav_core::WorldMap> map;
    uav_core::UavAgent::Input input;
    uav_core::FleetReference reference;
    std::map<int, uav_core::Neighbor> neighbors;
    std::vector<uav_core::Neighbor> nearby;
    std::shared_ptr<GoalHandle> goal;
    int count = 0;

    rclcpp::Publisher<uav_interfaces::msg::Setpoint>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<uav_interfaces::msg::UavState>::SharedPtr state_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<uav_interfaces::msg::AutopilotState>::SharedPtr autopilot_sub_;
    rclcpp::Subscription<uav_interfaces::msg::FormationReference>::SharedPtr reference_sub_;
    rclcpp::Subscription<uav_interfaces::msg::UavState>::SharedPtr states_sub_;
    rclcpp::Subscription<uav_interfaces::msg::LandingPad>::SharedPtr pad_sub_;
    rclcpp::Subscription<uav_interfaces::msg::PadDetection>::SharedPtr detection_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
    rclcpp::Service<UavCommand>::SharedPtr command_srv_;
    rclcpp_action::Server<FlyPath>::SharedPtr path_server_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UavAgentNode>());
    rclcpp::shutdown();
    return 0;
}
