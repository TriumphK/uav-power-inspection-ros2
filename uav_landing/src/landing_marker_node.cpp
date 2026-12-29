#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "uav_autopilot/convert.hpp"
#include "uav_fleet/convert.hpp"
#include "uav_interfaces/msg/landing_pad.hpp"
#include "uav_interfaces/msg/pad_detection.hpp"
#include "uav_interfaces/msg/uav_state.hpp"
#include "uav_landing/marker_detector.hpp"

using sensor_msgs::msg::Image;
using uav_interfaces::msg::UavState;

/*
    认停机坪的标识：订阅向下的相机，发布标识在 map 里的位置
    ---只有正在降落时才订阅图像，平时不占机载电脑；always:=true 一直开着
    ---图像和定位按时间对齐：等到拍照那一刻以后的定位来了，再插值算出相机当时的位姿
*/
class LandingMarkerNode: public rclcpp::Node
{
public:
    LandingMarkerNode(): Node("landing_marker_node"), detector(static_cast<int>(this->declare_parameter("threads", 1)))
    {
        id = static_cast<int>(this->declare_parameter("id", 1));
        always = this->declare_parameter("always", false);
        marked = this->declare_parameter("publish_image", false);
        // 相机装在哪里：机体系（前、左、上）。yaw 是图像的上方朝机头左边转了多少
        mount.x() = this->declare_parameter("camera.x", 0.0);
        mount.y() = this->declare_parameter("camera.y", 0.0);
        mount.z() = this->declare_parameter("camera.z", -0.05);
        const double yaw = this->declare_parameter("camera.yaw", 0.0);
        uav_core::Mat3 down;
        down << 0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0;
        mount_r = Eigen::AngleAxisd(yaw, uav_core::Vec3::UnitZ()).toRotationMatrix() * down;
        for (const auto& p : uav_fleet::load_pads(this->declare_parameter("site_file", std::string())))
        {
            detector.sizes[p.id] = p.size;
        }

        detection_pub_ =
            this->create_publisher<uav_interfaces::msg::PadDetection>("pad_detection", rclcpp::SensorDataQoS());
        if (marked)
        {
            image_pub_ = this->create_publisher<Image>("down/marked", 2);
        }
        pads_sub_ = this->create_subscription<uav_interfaces::msg::LandingPad>(
            "/pads", rclcpp::SensorDataQoS().keep_last(20),
            [this](const uav_interfaces::msg::LandingPad::ConstSharedPtr msg) { detector.sizes[msg->id] = msg->size; });
        states_sub_ = this->create_subscription<UavState>("/fleet/states", rclcpp::SensorDataQoS().keep_last(20),
                                                          [this](const UavState::ConstSharedPtr msg)
                                                          {
                                                              if (msg->id == id)
                                                              {
                                                                  want(always || msg->mode == UavState::LANDING);
                                                              }
                                                          });
        if (always)
        {
            want(true);
        }
    }

private:
    // 开关图像的订阅。没有人订阅时，Gazebo 也不渲染这个相机
    void want(bool on)
    {
        if (on == static_cast<bool>(image_sub_))
        {
            return;
        }
        if (!on)
        {
            RCLCPP_INFO(this->get_logger(), "Camera off. %d of %d images had a marker, %.1f ms each.", seen, images,
                        images > 0 ? total_ms / images : 0.0);
            image_sub_.reset();
            info_sub_.reset();
            odom_sub_.reset();
            pending.reset();
            odoms.clear();
            seen = images = 0;
            total_ms = 0.0;
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Camera on.");
        image_sub_ = this->create_subscription<Image>("down/image", rclcpp::QoS(2),
                                                      [this](const Image::ConstSharedPtr msg)
                                                      {
                                                          pending = msg;
                                                          try_pending();
                                                      });
        info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "down/camera_info", rclcpp::QoS(2),
            [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
            {
                camera = {msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
                have_camera = msg->k[0] > 0.0;
            });
        odom_sub_ =
            this->create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS().keep_last(20),
                                                               [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg)
                                                               {
                                                                   odoms.push_back(uav_autopilot::to_odom(*msg));
                                                                   while (odoms.size() > 100)
                                                                   {
                                                                       odoms.pop_front();
                                                                   }
                                                                   try_pending();
                                                               });
    }

    // 拍照那一刻的位姿
    bool pose_at(double stamp, uav_core::Vec3& p, uav_core::Quat& q) const
    {
        for (size_t i = 1; i < odoms.size(); ++i)
        {
            const auto &a = odoms[i - 1], &b = odoms[i];
            if (a.stamp <= stamp && stamp <= b.stamp)
            {
                const double k = b.stamp > a.stamp ? (stamp - a.stamp) / (b.stamp - a.stamp) : 0.0;
                p = a.p + k * (b.p - a.p);
                q = a.q.slerp(k, b.q);
                return true;
            }
        }
        return false;
    }

    void try_pending()
    {
        if (!pending || !have_camera || odoms.empty())
        {
            return;
        }
        const double stamp = uav_autopilot::to_seconds(pending->header.stamp);
        if (odoms.back().stamp < stamp)
        {
            return; // 那一刻以后的定位还没有来，等一等
        }
        const Image::ConstSharedPtr image = pending;
        pending.reset();
        uav_core::Vec3 p;
        uav_core::Quat q;
        if (!pose_at(stamp, p, q))
        {
            return;
        }
        const int width = static_cast<int>(image->width), height = static_cast<int>(image->height);
        const int channels = image->encoding == "mono8" ? 1 : 3;
        if (image->data.size() < static_cast<size_t>(image->step) * height ||
            (channels == 3 && image->encoding != "rgb8" && image->encoding != "bgr8"))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Cannot use %s images.",
                                 image->encoding.c_str());
            return;
        }
        gray.resize(static_cast<size_t>(width) * height);
        for (int y = 0; y < height; ++y)
        {
            const uint8_t* row = image->data.data() + static_cast<size_t>(y) * image->step;
            for (int x = 0; x < width; ++x)
            {
                gray[static_cast<size_t>(y) * width + x] = channels == 1 ? row[x] : row[3 * x + 1]; // 彩色的只用绿色
            }
        }
        const auto start = std::chrono::steady_clock::now();
        const uav_core::Mat3 r = q.toRotationMatrix();
        const auto found = detector.detect(gray.data(), width, height, camera, r * mount_r, p + r * mount, stamp);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        total_ms += ms;
        ++images;
        seen += found.empty() ? 0 : 1;
        for (const auto& o : found)
        {
            uav_interfaces::msg::PadDetection d;
            d.header.stamp = image->header.stamp;
            d.header.frame_id = "map";
            d.id = static_cast<uint8_t>(o.id);
            uav_autopilot::from_vec(o.p, d.position);
            d.yaw = static_cast<float>(o.yaw);
            d.sigma = static_cast<float>(o.sigma);
            d.tags = static_cast<uint8_t>(o.tags);
            d.compute_ms = static_cast<float>(ms);
            detection_pub_->publish(d);
        }
        if (marked && image_pub_->get_subscription_count() > 0)
        {
            publish_marked(*image, found, r * mount_r, p + r * mount);
        }
    }

    // 把找到的标识中心画在图上，方便看
    void publish_marked(const Image& image, const std::vector<uav_core::PadObservation>& found, const uav_core::Mat3& r,
                        const uav_core::Vec3& p)
    {
        Image out = image;
        out.encoding = "mono8";
        out.step = image.width;
        out.data = gray;
        for (const auto& o : found)
        {
            const uav_core::Vec3 c = r.transpose() * (o.p - p);
            const int u = static_cast<int>(camera.cx + camera.fx * c.x() / c.z());
            const int v = static_cast<int>(camera.cy + camera.fy * c.y() / c.z());
            for (int k = -20; k <= 20; ++k)
            {
                for (const auto& [x, y] : {std::pair{u + k, v}, std::pair{u, v + k}})
                {
                    if (x >= 0 && y >= 0 && x < static_cast<int>(image.width) && y < static_cast<int>(image.height))
                    {
                        out.data[static_cast<size_t>(y) * image.width + x] = std::abs(k) % 4 < 2 ? 255 : 0;
                    }
                }
            }
        }
        image_pub_->publish(out);
    }

    int id = 1;
    bool always = false;
    bool marked = false;
    uav_core::Vec3 mount = uav_core::Vec3::Zero();
    uav_core::Mat3 mount_r = uav_core::Mat3::Identity();
    uav_landing::MarkerDetector detector;
    uav_landing::CameraModel camera;
    bool have_camera = false;
    std::vector<uint8_t> gray;
    std::deque<uav_core::Odom> odoms;
    Image::ConstSharedPtr pending;
    int images = 0;
    int seen = 0;
    double total_ms = 0.0;
    rclcpp::Publisher<uav_interfaces::msg::PadDetection>::SharedPtr detection_pub_;
    rclcpp::Publisher<Image>::SharedPtr image_pub_;
    rclcpp::Subscription<Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<uav_interfaces::msg::LandingPad>::SharedPtr pads_sub_;
    rclcpp::Subscription<UavState>::SharedPtr states_sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LandingMarkerNode>());
    rclcpp::shutdown();
    return 0;
}
