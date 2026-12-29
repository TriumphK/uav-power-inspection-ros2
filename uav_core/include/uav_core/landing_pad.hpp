#ifndef UAV_CORE__LANDING_PAD_HPP_
#define UAV_CORE__LANDING_PAD_HPP_

#include <array>
#include <string>
#include <vector>

#include "uav_core/types.hpp"

/*
    停机坪和它的标识
    ---标识是大码套小码：外圈一个大的 AprilTag（tagCustom48h12，中间是空的），空的地方放一个小的（tag36h11）。
       远处看大的，快落地时大的看不全了就看小的
    ---编号就是停机坪的号：0 到 49 是固定的，50 到 63 是会走的平台。加一个新的停机坪，换一个编号打印出来就行
*/
namespace uav_core
{
struct PadInfo
{
    std::string name;
    int id = 0;              // 标识的编号，大码、小码相同
    bool moving = false;     // 是不是会走的平台
    Vec3 p = Vec3::Zero();   // 坪面中心；会走的平台填最近一次报告的位置
    Vec3 v = Vec3::Zero();
    double yaw = 0.0;
    double stamp = -1.0;     // 平台报告位置的时间，固定的不用管
    double size = 1.0;       // 标识的边长（含白边）m
    bool marker = true;      // false：没有标识，只按坐标落
};

// 一个码的四个角在坪面上的位置，顺序和 apriltag 库一样：从左下角开始逆时针
struct MarkerTag
{
    bool outer = true;
    std::array<Vec3, 4> corners;
};

struct MarkerLayout
{
    // 外圈的码一共 10 格宽，检测的边框是 6 格；中间空 2 格
    static constexpr double outer_border = 0.6;
    // 里面的小码连白边正好放进 2 格，检测的边框是 10 格里的 8 格
    static constexpr double inner_border = 0.2 * 0.8;

    static MarkerTag tag(double size, bool outer)
    {
        MarkerTag t;
        t.outer = outer;
        const double h = 0.5 * size * (outer ? outer_border : inner_border);
        t.corners = {Vec3(-h, -h, 0.0), Vec3(h, -h, 0.0), Vec3(h, h, 0.0), Vec3(-h, h, 0.0)};
        return t;
    }
};

// 相机看到一次标识，换算到 map 里的结果
struct PadObservation
{
    double stamp = -1.0; // 拍照的时间
    int id = -1;
    Vec3 p = Vec3::Zero();
    double yaw = 0.0;
    double sigma = 0.02; // 水平方向大概差多少 m
    int tags = 1;
};

/*
    估计停机坪现在在哪里、怎么走。x、y 各一个“位置、速度、加速度”的卡尔曼滤波（Singer 模型，
    加速度会慢慢回到 0），高度和航向用一阶滤波
    ---按拍照的时间更新，用的时候再推算到现在，图像晚到 0.1 s 也不影响
    ---固定的和会走的用同一份，固定的只是过程噪声小
*/
class PadTracker
{
public:
    double acc_sigma = 0.9;   // 平台的加速度大概多大 m/s^2
    double acc_time = 1.2;    // 加速度大概能保持多久 s
    double lost_after = 0.6;  // 多久没看到算丢了 s
    double reset_after = 4.0; // 多久没看到就重新开始 s
    int need = 3;             // 看到几次才算数

    void reset(bool moving_pad)
    {
        moving = moving_pad;
        count = 0;
        last = -1.0;
    }

    void update(const PadObservation& o)
    {
        if (count > 0 && o.stamp <= last)
        {
            return;
        }
        if (count > 0 && o.stamp - last > reset_after)
        {
            count = 0;
        }
        const double r = o.sigma * o.sigma;
        if (count == 0)
        {
            for (int k = 0; k < 2; ++k)
            {
                x[k] = Vec3(o.p[k], 0.0, 0.0);
                cov[k].setZero();
                cov[k](0, 0) = r;
                cov[k](1, 1) = moving ? 1.0 : 1e-4;
                cov[k](2, 2) = moving ? acc_sigma * acc_sigma : 1e-8;
            }
            z = o.p.z();
            heading = o.yaw;
            last = o.stamp;
            count = 1;
            return;
        }
        const double dt = o.stamp - last;
        // 一次跳得太远，多半是认错了，不用；连着几次都这样就是真的
        const Vec3 guess = predict(o.stamp);
        const double jump = std::hypot(o.p.x() - guess.x(), o.p.y() - guess.y());
        const double limit = 0.35 + 6.0 * o.sigma + 1.0 * dt;
        if (jump > limit && ++rejected < 4)
        {
            return;
        }
        if (jump > limit)
        {
            count = 0;
            rejected = 0;
            update(o);
            return;
        }
        rejected = 0;
        const Mat3 f = transition(dt);
        // 加速度是一阶马尔可夫过程，位置、速度的过程噪声由它积分出来
        const double keep = std::exp(-2.0 * dt / acc_time);
        const double qa = moving ? acc_sigma * acc_sigma * (1.0 - keep) : 0.0;
        const Vec3 g(0.5 * dt * dt, dt, 1.0);
        Mat3 w = qa * g * g.transpose();
        w(0, 0) += 1e-7;
        for (int k = 0; k < 2; ++k)
        {
            x[k] = f * x[k];
            cov[k] = f * cov[k] * f.transpose() + w;
            const double sum = cov[k](0, 0) + r;
            const Vec3 gain = cov[k].col(0) / sum;
            x[k] += gain * (o.p[k] - x[k][0]);
            const Mat3 old = cov[k];
            cov[k] = old - gain * old.row(0);
        }
        const double a = clamp(dt / 0.3, 0.05, 0.5);
        z += a * (o.p.z() - z);
        heading = wrap_angle(heading + a * wrap_angle(o.yaw - heading));
        last = o.stamp;
        ++count;
    }

    bool valid(double now) const
    {
        return count >= need && now - last < reset_after;
    }

    // 刚刚还看得到
    bool fresh(double now) const
    {
        return count >= need && now - last < lost_after;
    }

    double age(double now) const
    {
        return count > 0 ? now - last : 1e9;
    }

    Vec3 predict(double t) const
    {
        const Mat3 f = transition(clamp(t - last, 0.0, reset_after));
        return Vec3((f * x[0]).x(), (f * x[1]).x(), z);
    }

    Vec3 velocity(double t) const
    {
        const Mat3 f = transition(clamp(t - last, 0.0, reset_after));
        return Vec3((f * x[0]).y(), (f * x[1]).y(), 0.0);
    }

    Vec3 acceleration(double t) const
    {
        const double k = std::exp(-clamp(t - last, 0.0, reset_after) / acc_time);
        return Vec3(x[0].z() * k, x[1].z() * k, 0.0);
    }

    double yaw() const
    {
        return heading;
    }

    double sigma(double t) const
    {
        const Mat3 f = transition(clamp(t - last, 0.0, reset_after));
        double sum = 0.0;
        for (int k = 0; k < 2; ++k)
        {
            sum += (f * cov[k] * f.transpose())(0, 0);
        }
        return std::sqrt(std::max(0.0, sum));
    }

private:
    Mat3 transition(double dt) const
    {
        const double t = acc_time, e = std::exp(-dt / t);
        Mat3 f = Mat3::Identity();
        f(0, 1) = dt;
        f(0, 2) = t * t * (e - 1.0 + dt / t);
        f(1, 2) = t * (1.0 - e);
        f(2, 2) = e;
        return f;
    }

    bool moving = false;
    int count = 0;
    int rejected = 0;
    double last = -1.0;
    std::array<Vec3, 2> x = {Vec3::Zero(), Vec3::Zero()};
    std::array<Mat3, 2> cov = {Mat3::Identity(), Mat3::Identity()};
    double z = 0.0;
    double heading = 0.0;
};
} // namespace uav_core

#endif // UAV_CORE__LANDING_PAD_HPP_
