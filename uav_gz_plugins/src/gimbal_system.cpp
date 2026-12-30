#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/float.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace uav_gz_plugins
{
/*
    Gazebo 里的云台：只管俯仰。给它一个角度，机身怎么晃它都对着那个角度，和真的增稳云台一样
    ---角度是和水平面的夹角 rad，往下为正，0 是平着看
    ---目标：/model/<名字>/gimbal/command
    ---状态：/model/<名字>/gimbal/state，关节的角度（和机身的夹角）、转多快，每秒 50 次。带着仿真时间，照片是哪个角度拍的就能对上
    ---参数：<joint> 关节的名字，<link> 机身，<speed> 最快转多快 rad/s，<lower>、<upper> 关节能转到哪里 rad
*/
class GimbalSystem: public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
    {
        const gz::sim::Model model(entity);
        joint_name = sdf->Get<std::string>("joint", "gimbal_joint").first;
        speed = sdf->Get<double>("speed", 1.5).first;
        lower = sdf->Get<double>("lower", -0.9).first;
        upper = sdf->Get<double>("upper", 1.65).first;
        link = gz::sim::Link(model.LinkByName(ecm, sdf->Get<std::string>("link", "base_link").first));
        joint = gz::sim::Joint(model.JointByName(ecm, joint_name));
        if (!link.Valid(ecm) || !joint.Valid(ecm))
        {
            gzerr << "GimbalSystem: no gimbal joint in " << model.Name(ecm) << std::endl;
            return;
        }
        joint.EnablePositionCheck(ecm);
        joint.EnableVelocityCheck(ecm);
        const std::string prefix = "/model/" + model.Name(ecm) + "/gimbal";
        node.Subscribe(prefix + "/command", &GimbalSystem::on_command, this);
        state_pub = node.Advertise<gz::msgs::Model>(prefix + "/state");
        valid = true;
    }

    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (!valid || info.paused || info.dt <= std::chrono::steady_clock::duration::zero())
        {
            return;
        }
        const auto pose = link.WorldPose(ecm);
        const auto position = joint.Position(ecm);
        if (!pose || !position || position->empty())
        {
            return;
        }
        double want;
        {
            std::lock_guard<std::mutex> lock(mutex);
            want = target;
        }
        // 机头低了多少，云台就少转多少
        const auto nose = pose->Rot().RotateVector(gz::math::Vector3d::UnitX);
        const double body = std::asin(std::clamp(-nose.Z(), -1.0, 1.0));
        const double angle = position->front();
        const double error = std::clamp(want - body, lower, upper) - angle;
        const double dt = std::chrono::duration<double>(info.dt).count();
        const double rate = std::clamp(error / std::max(dt, 0.02), -speed, speed);
        joint.SetVelocity(ecm, {rate});

        const double now = std::chrono::duration<double>(info.simTime).count();
        if (now - last_state >= 0.0199)
        {
            last_state = now;
            const auto velocity = joint.Velocity(ecm);
            gz::msgs::Model msg;
            const auto whole = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
            msg.mutable_header()->mutable_stamp()->set_sec(whole.count());
            msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - whole).count()));
            auto* j = msg.add_joint();
            j->set_name(joint_name);
            j->mutable_axis1()->set_position(angle);
            j->mutable_axis1()->set_velocity(velocity && !velocity->empty() ? velocity->front() : 0.0);
            state_pub.Publish(msg);
        }
    }

private:
    void on_command(const gz::msgs::Float& msg)
    {
        if (std::isfinite(msg.data()))
        {
            std::lock_guard<std::mutex> lock(mutex);
            target = msg.data();
        }
    }

    bool valid = false;
    std::string joint_name;
    double speed = 1.5, lower = -0.9, upper = 1.65;
    gz::sim::Link link;
    gz::sim::Joint joint;
    gz::transport::Node node;
    gz::transport::Node::Publisher state_pub;
    std::mutex mutex;
    double target = 0.0;
    double last_state = -1.0;
};
} // namespace uav_gz_plugins

GZ_ADD_PLUGIN(uav_gz_plugins::GimbalSystem, gz::sim::System, uav_gz_plugins::GimbalSystem::ISystemConfigure,
              uav_gz_plugins::GimbalSystem::ISystemPreUpdate)
