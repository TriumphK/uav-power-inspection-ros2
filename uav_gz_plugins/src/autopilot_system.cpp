#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/transport/Node.hh>

#include "uav_core/simple_autopilot.hpp"

namespace uav_gz_plugins
{
/*
    Gazebo 里的内置飞控，不装 PX4 时用它
    ---每个物理步都算一次，电脑慢、仿真慢也不影响飞得稳不稳
    ---控制算法在 uav_core/simple_autopilot.hpp，和不用 Gazebo 的快速仿真是同一份
    ---目标：/model/<名字>/autopilot/setpoint，[解锁, 停桨, 位置 3, 速度 3, 加速度 3, 航向, 转弯速度]
    ---状态：/model/<名字>/autopilot/state，[已解锁, 听机载电脑的, 在地上, 电量, 推力 N]，每秒 20 次
    ---参数：<airframe> x500 或者 fast250，<battery> 一开始的电量，<battery_faster> 耗电比真的快多少倍
*/
class AutopilotSystem: public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
    {
        model = gz::sim::Model(entity);
        const auto airframe = uav_core::Airframe::by_name(sdf->Get<std::string>("airframe", "x500").first);
        autopilot = uav_core::SimpleAutopilot(airframe);
        autopilot.set_battery(sdf->Get<double>("battery", 1.0).first);
        autopilot.battery_faster = sdf->Get<double>("battery_faster", 1.0).first;
        link = gz::sim::Link(model.LinkByName(ecm, sdf->Get<std::string>("link", "base_link").first));
        if (!link.Valid(ecm))
        {
            gzerr << "AutopilotSystem: no link to control in " << model.Name(ecm) << std::endl;
            return;
        }
        link.EnableVelocityChecks(ecm);
        motors.mutable_velocity()->Resize(4, 0.0);
        ecm.CreateComponent(model.Entity(), gz::sim::components::Actuators(motors));

        const std::string prefix = "/model/" + model.Name(ecm) + "/autopilot";
        node.Subscribe(prefix + "/setpoint", &AutopilotSystem::on_setpoint, this);
        state_pub = node.Advertise<gz::msgs::Float_V>(prefix + "/state");
        valid = true;
    }

    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (!valid || info.paused || info.dt <= std::chrono::steady_clock::duration::zero())
        {
            return;
        }
        const double now = std::chrono::duration<double>(info.simTime).count();
        const double dt = std::chrono::duration<double>(info.dt).count();
        const auto pose = link.WorldPose(ecm);
        const auto v = link.WorldLinearVelocity(ecm);
        const auto w = link.WorldAngularVelocity(ecm);
        if (!pose || !v || !w)
        {
            return;
        }
        uav_core::Odom s;
        s.stamp = now;
        s.p = uav_core::Vec3(pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z());
        s.q = uav_core::Quat(pose->Rot().W(), pose->Rot().X(), pose->Rot().Y(), pose->Rot().Z());
        s.v = uav_core::Vec3(v->X(), v->Y(), v->Z());
        s.w = s.q.conjugate() * uav_core::Vec3(w->X(), w->Y(), w->Z());

        uav_core::Setpoint target;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (received)
            {
                // 时间以收到的这一刻为准，不受两边时钟的影响
                received = false;
                setpoint.stamp = now;
            }
            target = setpoint;
        }
        const auto speeds = autopilot.update(now, s, target, dt);
        for (int i = 0; i < 4; ++i)
        {
            motors.set_velocity(i, speeds[i]);
        }
        auto* component = ecm.Component<gz::sim::components::Actuators>(model.Entity());
        if (component)
        {
            component->Data() = motors;
            ecm.SetChanged(model.Entity(), gz::sim::components::Actuators::typeId, gz::sim::ComponentState::PeriodicChange);
        }
        if (now - last_state >= 0.05)
        {
            last_state = now;
            const auto state = autopilot.state(now);
            gz::msgs::Float_V msg;
            msg.add_data(state.armed ? 1.0F : 0.0F);
            msg.add_data(state.offboard ? 1.0F : 0.0F);
            msg.add_data(state.landed ? 1.0F : 0.0F);
            msg.add_data(static_cast<float>(state.battery));
            msg.add_data(static_cast<float>(autopilot.flight_controller().thrust()));
            state_pub.Publish(msg);
        }
    }

private:
    void on_setpoint(const gz::msgs::Float_V& msg)
    {
        if (msg.data_size() < 13)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex);
        setpoint.arm = msg.data(0) > 0.5F;
        setpoint.kill = msg.data(1) > 0.5F;
        for (int k = 0; k < 3; ++k)
        {
            setpoint.p[k] = msg.data(2 + k);
            setpoint.v[k] = msg.data(5 + k);
            setpoint.a[k] = msg.data(8 + k);
        }
        setpoint.yaw = msg.data(11);
        setpoint.yaw_rate = msg.data(12);
        received = true;
    }

    bool valid = false;
    gz::sim::Model model;
    gz::sim::Link link;
    uav_core::SimpleAutopilot autopilot;
    gz::msgs::Actuators motors;
    gz::transport::Node node;
    gz::transport::Node::Publisher state_pub;
    std::mutex mutex;
    uav_core::Setpoint setpoint;
    bool received = false;
    double last_state = -1.0;
};
} // namespace uav_gz_plugins

GZ_ADD_PLUGIN(uav_gz_plugins::AutopilotSystem, gz::sim::System, uav_gz_plugins::AutopilotSystem::ISystemConfigure,
              uav_gz_plugins::AutopilotSystem::ISystemPreUpdate)
