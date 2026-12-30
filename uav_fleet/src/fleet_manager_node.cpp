#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "uav_core/fleet_manager.hpp"
#include "uav_core/map_loader.hpp"
#include "uav_fleet/convert.hpp"
#include "uav_interfaces/srv/fleet_command.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;
using uav_interfaces::msg::FormationReference;
using uav_interfaces::srv::FleetCommand;

/*
    编队管理，整个编队只有一个，跑在地面站或者其中一架上
    ---收 /fleet/command，按每架报告的状态决定谁在编队里、谁该在哪里，每秒 50 次发布 /fleet/reference
    ---算法在 uav_core/fleet_manager.hpp，这里只收发消息、画 RViz 里的图
*/
class FleetManagerNode: public rclcpp::Node
{
public:
    FleetManagerNode(): Node("fleet_manager_node")
    {
        uav_core::FleetConfig c;
        c.height = this->declare_parameter("height", c.height);
        c.speed = this->declare_parameter("speed", c.speed);
        c.shift_speed = this->declare_parameter("shift_speed", c.shift_speed);
        c.max_yaw_rate = this->declare_parameter("max_yaw_rate", c.max_yaw_rate);
        c.slow_error = this->declare_parameter("slow_error", c.slow_error);
        c.stop_error = this->declare_parameter("stop_error", c.stop_error);
        c.formed_error = this->declare_parameter("formed_error", c.formed_error);
        c.report_age = this->declare_parameter("report_age", c.report_age);
        c.gather_time = this->declare_parameter("gather_time", c.gather_time);
        c.tail = this->declare_parameter("tail", c.tail);
        c.close_gap = this->declare_parameter("close_gap", c.close_gap);
        c.shape.name = this->declare_parameter("pattern", c.shape.name);
        c.shape.spacing = this->declare_parameter("spacing", c.shape.spacing);
        c.shape.side = this->declare_parameter("bracket.side", c.shape.side);
        c.shape.gap = this->declare_parameter("bracket.gap", c.shape.gap);
        c.shape.top = this->declare_parameter("bracket.top", c.shape.top);
        c.shape.look = this->declare_parameter("bracket.look", c.shape.look);
        manager = std::make_unique<uav_core::FleetManager>(c);
        const std::string map_file = this->declare_parameter("map_file", std::string());
        if (!map_file.empty())
        {
            map = uav_core::load_world_map(map_file);
        }
        // 编队管理自己不避障，地图只用来画图
        map_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/site/map", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String::ConstSharedPtr msg)
            {
                try
                {
                    map = uav_core::parse_world_map(msg->data);
                }
                catch (const std::exception& e)
                {
                    RCLCPP_ERROR(this->get_logger(), "The new obstacle map is not used: %s", e.what());
                }
            });

        reference_pub_ =
            this->create_publisher<FormationReference>("/fleet/reference", rclcpp::SensorDataQoS().keep_last(1));
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/fleet/markers", 5);
        states_sub_ = this->create_subscription<uav_interfaces::msg::UavState>(
            "/fleet/states", rclcpp::SensorDataQoS().keep_last(50),
            [this](const uav_interfaces::msg::UavState::ConstSharedPtr msg)
            {
                manager->report(uav_fleet::to_report(*msg));
                states[msg->id] = *msg;
            });
        command_srv_ = this->create_service<FleetCommand>(
            "/fleet/command", [this](const FleetCommand::Request::SharedPtr request,
                                     FleetCommand::Response::SharedPtr response) { on_command(*request, *response); });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 20ms, std::bind(&FleetManagerNode::on_timer, this));
    }

private:
    void on_command(const FleetCommand::Request& request, FleetCommand::Response& response)
    {
        if (request.command < FleetCommand::Request::FORM || request.command > FleetCommand::Request::HOME)
        {
            response.message = "不认识的命令";
            return;
        }
        uav_core::FleetOrder o;
        o.type = static_cast<uav_core::FleetOrder::Type>(request.command);
        o.uavs.assign(request.uavs.begin(), request.uavs.end());
        o.pattern = request.pattern;
        o.spacing = request.spacing;
        o.speed = request.speed;
        o.yaw = request.yaw;
        for (const auto& w : request.waypoints)
        {
            o.path.push_back(uav_fleet::to_point(w));
        }
        response.message = manager->order(o, this->now().seconds());
        response.success = response.message.empty();
        RCLCPP_INFO(this->get_logger(), "Fleet command %d %s: %s", request.command, request.pattern.c_str(),
                    response.success ? "ok" : response.message.c_str());
    }

    void on_timer()
    {
        const double now = this->now().seconds();
        const double dt = last_time > 0.0 ? uav_core::clamp(now - last_time, 0.0, 0.2) : 0.0;
        last_time = now;
        const auto r = manager->step(now, dt);
        reference_pub_->publish(uav_fleet::from_reference(r));
        if (r.phase != last_phase)
        {
            static const char* names[] = {"IDLE", "GATHERING", "FORMING", "HOLDING", "MOVING", "HOMING"};
            RCLCPP_INFO(this->get_logger(), "Fleet: %s, %s, %zu in formation.", names[static_cast<int>(r.phase)],
                        r.pattern.c_str(), r.slots.size());
            last_phase = r.phase;
        }
        if (++count % 10 == 0 && marker_pub_->get_subscription_count() > 0)
        {
            draw(r);
        }
    }

    // RViz 里的图：每架的位置、编号、状态，编队的目标，障碍物
    void draw(const uav_core::FleetReference& r)
    {
        using visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray all;
        const auto make =
            [this](const std::string& ns, int id, int type, double sx, double sy, double sz, std::array<float, 4> c)
        {
            Marker m;
            m.header.frame_id = "map";
            m.header.stamp = this->now();
            m.ns = ns;
            m.id = id;
            m.type = type;
            m.scale.x = sx;
            m.scale.y = sy;
            m.scale.z = sz;
            m.color.r = c[0];
            m.color.g = c[1];
            m.color.b = c[2];
            m.color.a = c[3];
            m.pose.orientation.w = 1.0;
            m.lifetime = rclcpp::Duration::from_seconds(1.0);
            return m;
        };
        const double zoom = map.indoor ? 1.0 : 2.5; // 室外地方大，飞机画大一点才看得见
        for (const auto& [id, s] : states)
        {
            const bool in = s.mode == uav_interfaces::msg::UavState::FORMATION;
            const bool alone =
                s.mode == uav_interfaces::msg::UavState::TASK || s.mode == uav_interfaces::msg::UavState::FLY;
            const std::array<float, 4> color = in      ? std::array<float, 4>{0.2F, 0.6F, 1.0F, 1.0F}
                                               : alone ? std::array<float, 4>{1.0F, 0.6F, 0.1F, 1.0F}
                                                       : std::array<float, 4>{0.7F, 0.7F, 0.7F, 1.0F};
            auto body =
                make("uav", id, Marker::CYLINDER, 2.0 * zoom * s.radius, 2.0 * zoom * s.radius, 0.12 * zoom, color);
            body.pose.position = s.position;
            all.markers.push_back(body);
            auto nose = make("nose", id, Marker::ARROW, 1.8 * zoom * s.radius, 0.08 * zoom, 0.08 * zoom, color);
            nose.pose.position = s.position;
            nose.pose.orientation.w = std::cos(0.5 * s.yaw);
            nose.pose.orientation.z = std::sin(0.5 * s.yaw);
            all.markers.push_back(nose);
            auto text = make("text", id, Marker::TEXT_VIEW_FACING, 0.0, 0.0, 0.5 * zoom, {1.0F, 1.0F, 1.0F, 1.0F});
            text.pose.position = s.position;
            text.pose.position.z += 0.7 * zoom;
            text.text = std::to_string(id) + " " + s.mode_name;
            all.markers.push_back(text);
        }
        for (const auto& s : r.slots)
        {
            auto slot =
                make("slot", s.id, Marker::SPHERE, 0.25 * zoom, 0.25 * zoom, 0.25 * zoom, {0.3F, 1.0F, 0.4F, 0.6F});
            uav_fleet::from_vec(s.p, slot.pose.position);
            all.markers.push_back(slot);
        }
        int k = 0;
        for (const auto& c : map.capsules)
        {
            auto line = make("line", k++, Marker::LINE_STRIP, std::max(0.05, 2.0 * std::min(c.radius, 0.3)), 0.0, 0.0,
                             {0.8F, 0.75F, 0.5F, 0.8F});
            line.points.resize(2);
            uav_fleet::from_vec(c.a, line.points[0]);
            uav_fleet::from_vec(c.b, line.points[1]);
            all.markers.push_back(line);
        }
        for (const auto& b : map.boxes)
        {
            auto box = make("box", k++, Marker::CUBE, 2.0 * b.half.x(), 2.0 * b.half.y(), 2.0 * b.half.z(),
                            {0.6F, 0.65F, 0.7F, 0.35F});
            uav_fleet::from_vec(b.center, box.pose.position);
            box.pose.orientation.w = std::cos(0.5 * b.yaw);
            box.pose.orientation.z = std::sin(0.5 * b.yaw);
            all.markers.push_back(box);
        }
        marker_pub_->publish(all);
    }

    std::unique_ptr<uav_core::FleetManager> manager;
    uav_core::WorldMap map;
    std::map<int, uav_interfaces::msg::UavState> states;
    uav_core::FleetPhase last_phase = uav_core::FleetPhase::Idle;
    double last_time = -1.0;
    int count = 0;
    rclcpp::Publisher<FormationReference>::SharedPtr reference_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Subscription<uav_interfaces::msg::UavState>::SharedPtr states_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
    rclcpp::Service<FleetCommand>::SharedPtr command_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FleetManagerNode>());
    rclcpp::shutdown();
    return 0;
}
