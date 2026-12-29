#ifndef UAV_LANDING__MARKER_DETECTOR_HPP_
#define UAV_LANDING__MARKER_DETECTOR_HPP_

#include <complex>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

extern "C"
{
#include "apriltag/apriltag.h"
#include "apriltag/tag36h11.h"
#include "apriltag/tagCustom48h12.h"
}

#include "uav_core/landing_pad.hpp"
#include "uav_core/types.hpp"

/*
    从向下的相机图像里找停机坪的标识，算出它在 map 里的位置和朝向
    ---远处认外圈的大码，近处大码看不全了认中间的小码，两个都看得到就一起用
    ---停机坪是平的，飞机的横滚、俯仰由 IMU 给出，所以只剩位置、高度、朝向四个未知数，一步就能解出来，
       也没有平面标识常见的“翻转”歧义
*/
namespace uav_landing
{
using uav_core::Mat3;
using uav_core::Vec3;

struct CameraModel
{
    double fx = 381.0, fy = 381.0, cx = 320.0, cy = 240.0;
};

class MarkerDetector
{
public:
    explicit MarkerDetector(int threads = 1)
    {
        outer = tagCustom48h12_create();
        inner = tag36h11_create();
        // 只认前 64 个编号：误认更少，解码表也从 2 GB 降到几 MB
        outer->ncodes = 64;
        inner->ncodes = 64;
        detector = apriltag_detector_create();
        apriltag_detector_add_family_bits(detector, outer, 2);
        apriltag_detector_add_family_bits(detector, inner, 1);
        detector->nthreads = threads;
        detector->quad_sigma = 0.0;
        detector->refine_edges = 1;
    }

    ~MarkerDetector()
    {
        apriltag_detector_destroy(detector);
        outer->ncodes = 42211; // 释放时按原来的大小
        inner->ncodes = 587;
        tagCustom48h12_destroy(outer);
        tag36h11_destroy(inner);
    }

    MarkerDetector(const MarkerDetector&) = delete;
    MarkerDetector& operator=(const MarkerDetector&) = delete;

    std::map<int, double> sizes; // 编号 -> 标识的边长（含白边）m

    // image：8 位灰度，一行 width 个字节。camera_r、camera_p：相机（x 右、y 下、z 前）在 map 里的姿态和位置
    std::vector<uav_core::PadObservation> detect(const uint8_t* image, int width, int height, const CameraModel& k,
                                                 const Mat3& camera_r, const Vec3& camera_p, double stamp)
    {
        // 上一次离得远就用原来的分辨率，离得近缩小一半，快一倍多
        detector->quad_decimate = last_height > 4.0 ? 1.0F : last_height > 1.2 ? 1.5F : 2.0F;
        image_u8_t im = {width, height, width, const_cast<uint8_t*>(image)};
        zarray_t* found = apriltag_detector_detect(detector, &im);

        // 同一个停机坪的大码、小码放到一起
        struct Match
        {
            std::vector<std::complex<double>> pad, ground;
            int tags = 0;
        };
        std::map<int, Match> pads;
        for (int i = 0; i < zarray_size(found); ++i)
        {
            apriltag_detection_t* d = nullptr;
            zarray_get(found, i, &d);
            const auto size = sizes.find(d->id);
            const bool big = d->family == outer;
            if (size == sizes.end() || d->decision_margin < (big ? 20.0F : 30.0F) || d->hamming > (big ? 2 : 1))
            {
                continue;
            }
            // 四个角在“离地 1 m”的平面上的位置
            std::vector<std::complex<double>> ground;
            for (int c = 0; c < 4; ++c)
            {
                const Vec3 ray = camera_r * Vec3((d->p[c][0] - k.cx) / k.fx, (d->p[c][1] - k.cy) / k.fy, 1.0);
                if (ray.z() > -0.2)
                {
                    break; // 几乎是平着看的，不准
                }
                ground.emplace_back(ray.x() / -ray.z(), ray.y() / -ray.z());
            }
            if (ground.size() < 4)
            {
                continue;
            }
            const auto tag = uav_core::MarkerLayout::tag(size->second, big);
            Match& m = pads[d->id];
            for (int c = 0; c < 4; ++c)
            {
                m.pad.emplace_back(tag.corners[c].x(), tag.corners[c].y());
                m.ground.push_back(ground[c]);
            }
            ++m.tags;
        }
        apriltag_detections_destroy(found);

        std::vector<uav_core::PadObservation> out;
        for (const auto& [id, m] : pads)
        {
            // ground = a * pad + b，a 的模是 1 / 高度，辐角是朝向；b 是水平偏移 / 高度
            std::complex<double> mp = 0.0, mg = 0.0;
            for (size_t i = 0; i < m.pad.size(); ++i)
            {
                mp += m.pad[i];
                mg += m.ground[i];
            }
            mp /= static_cast<double>(m.pad.size());
            mg /= static_cast<double>(m.pad.size());
            std::complex<double> up = 0.0;
            double down = 0.0;
            for (size_t i = 0; i < m.pad.size(); ++i)
            {
                up += std::conj(m.pad[i] - mp) * (m.ground[i] - mg);
                down += std::norm(m.pad[i] - mp);
            }
            const std::complex<double> a = up / down, b = mg - a * mp;
            if (std::abs(a) < 1e-3)
            {
                continue;
            }
            const double h = 1.0 / std::abs(a);
            // 残差大说明不是平的，或者认错了
            double error = 0.0;
            for (size_t i = 0; i < m.pad.size(); ++i)
            {
                error = std::max(error, std::abs(a * m.pad[i] + b - m.ground[i]));
            }
            if (error > 0.06)
            {
                continue;
            }
            uav_core::PadObservation o;
            o.stamp = stamp;
            o.id = id;
            o.p = camera_p + Vec3(b.real() * h, b.imag() * h, -h);
            o.yaw = std::arg(a);
            o.sigma = 0.005 + 0.004 * h + 0.5 * error * h;
            o.tags = m.tags;
            out.push_back(o);
            last_height = h;
        }
        if (out.empty())
        {
            last_height = std::min(10.0, last_height + 0.5); // 找不到就慢慢换成更仔细的
        }
        return out;
    }

private:
    apriltag_family_t* outer = nullptr;
    apriltag_family_t* inner = nullptr;
    apriltag_detector_t* detector = nullptr;
    double last_height = 10.0;
};
} // namespace uav_landing

#endif // UAV_LANDING__MARKER_DETECTOR_HPP_
