#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_core/random.hpp"
#include "uav_landing/marker_detector.hpp"

using uav_core::Mat3;
using uav_core::Vec3;

namespace
{
// 用 apriltag 库自己画的图案拼成一个停机坪标识：外圈大码，中间小码
class Pad
{
public:
    explicit Pad(int id)
    {
        apriltag_family_t* outer = tagCustom48h12_create();
        apriltag_family_t* inner = tag36h11_create();
        big = apriltag_to_image(outer, id);
        small = apriltag_to_image(inner, id);
        tagCustom48h12_destroy(outer);
        tag36h11_destroy(inner);
    }

    ~Pad()
    {
        image_u8_destroy(big);
        image_u8_destroy(small);
    }

    // 坪面上一点的亮度，x 朝前（图的右边），y 朝左（图的上边），边长 1
    double at(double x, double y) const
    {
        const double u = x + 0.5, v = 0.5 - y;
        if (u < 0.0 || v < 0.0 || u >= 1.0 || v >= 1.0)
        {
            return 120.0; // 地面
        }
        if (u >= 0.4 && u < 0.6 && v >= 0.4 && v < 0.6)
        {
            return pick(small, (u - 0.4) * 5.0, (v - 0.4) * 5.0);
        }
        return pick(big, u, v);
    }

private:
    static double pick(const image_u8_t* im, double u, double v)
    {
        return im->buf[static_cast<int>(v * im->height) * im->stride + static_cast<int>(u * im->width)] > 127 ? 230.0
                                                                                                              : 25.0;
    }

    image_u8_t* big = nullptr;
    image_u8_t* small = nullptr;
};

struct View
{
    std::vector<uint8_t> image;
    Mat3 r;
    Vec3 p;
};

// 从 p 往下看：每个像素取 3 x 3 个点平均
View shoot(const Pad& pad, double pad_yaw, const Vec3& p, double roll, double pitch, double yaw,
           const uav_landing::CameraModel& k, uav_core::Random& random)
{
    View v;
    v.p = p;
    Mat3 down;
    down << 0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0;
    v.r = (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
           Eigen::AngleAxisd(roll, Vec3::UnitX()))
              .toRotationMatrix() *
          down;
    v.image.resize(640 * 480);
    const double c = std::cos(-pad_yaw), s = std::sin(-pad_yaw);
    for (int y = 0; y < 480; ++y)
    {
        for (int x = 0; x < 640; ++x)
        {
            double sum = 0.0;
            for (int i = 0; i < 9; ++i)
            {
                const Vec3 ray =
                    v.r * Vec3((x + (i % 3 + 0.5) / 3.0 - k.cx) / k.fx, (y + (i / 3 + 0.5) / 3.0 - k.cy) / k.fy, 1.0);
                const Vec3 hit = p + ray * (-p.z() / ray.z());
                sum += pad.at(c * hit.x() - s * hit.y(), s * hit.x() + c * hit.y());
            }
            v.image[y * 640 + x] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, sum / 9.0 + random.gauss(3.0))));
        }
    }
    return v;
}
} // namespace

// 从 9 m 高到 0.25 m，都要认得出来，位置、朝向要准
TEST(Marker, FarAndNear)
{
    const Pad pad(7);
    uav_core::Random random(4);
    uav_landing::MarkerDetector detector;
    detector.sizes[7] = 1.0;
    const uav_landing::CameraModel k;
    for (const double h : {9.0, 6.0, 3.0, 1.5, 0.8, 0.4, 0.25})
    {
        const double yaw = random.uniform(-3.0, 3.0), side = std::min(0.8, 0.2 * h);
        const auto v = shoot(pad, yaw, Vec3(side, -0.5 * side, h), 0.05, -0.08, random.uniform(-3.0, 3.0), k, random);
        std::vector<uav_core::PadObservation> found;
        for (int i = 0; i < 3 && found.empty(); ++i) // 第一次可能还没换到合适的分辨率
        {
            found = detector.detect(v.image.data(), 640, 480, k, v.r, v.p, 1.0);
        }
        ASSERT_EQ(found.size(), 1U) << h;
        EXPECT_EQ(found[0].id, 7);
        EXPECT_LT(std::hypot(found[0].p.x(), found[0].p.y()), 0.01 + 0.006 * h) << h;
        EXPECT_NEAR(found[0].p.z(), 0.0, 0.01 + 0.01 * h) << h;
        EXPECT_NEAR(std::abs(uav_core::wrap_angle(found[0].yaw - yaw)), 0.0, 0.03) << h;
    }
}

// 编号不在表里的标识，不能当成停机坪
TEST(Marker, UnknownNumber)
{
    const Pad pad(9);
    uav_core::Random random(4);
    uav_landing::MarkerDetector detector;
    detector.sizes[7] = 1.0;
    const uav_landing::CameraModel k;
    const auto v = shoot(pad, 0.0, Vec3(0.0, 0.0, 2.0), 0.0, 0.0, 0.0, k, random);
    EXPECT_TRUE(detector.detect(v.image.data(), 640, 480, k, v.r, v.p, 1.0).empty());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
