#ifndef UAV_RL_LANDING__NETWORK_HPP_
#define UAV_RL_LANDING__NETWORK_HPP_

#include <cmath>
#include <vector>

#include <Eigen/Dense>

#include "uav_core/mlp.hpp"

/*
    能训练的全连接网络：一批一批地算，会反向传播，用 Adam 更新
    ---结构和 uav_core 的 Mlp 一样，训练完用 to_mlp 换过去，机载只要那个小的
*/
namespace uav_rl_landing
{
using Matrix = Eigen::MatrixXf;
using Vector = Eigen::VectorXf;

class Network
{
public:
    Network() = default;

    Network(const std::vector<int>& layer_sizes, uint64_t seed, double last_scale)
    {
        set(uav_core::Mlp(layer_sizes, seed, last_scale));
    }

    void set(const uav_core::Mlp& m)
    {
        sizes = m.sizes;
        w.clear();
        b.clear();
        size_t k = 0;
        for (size_t l = 0; l + 1 < sizes.size(); ++l)
        {
            Matrix a(sizes[l + 1], sizes[l]);
            Vector c(sizes[l + 1]);
            for (int j = 0; j < sizes[l + 1]; ++j)
            {
                for (int i = 0; i < sizes[l]; ++i)
                {
                    a(j, i) = static_cast<float>(m.weights[k++]);
                }
                c(j) = static_cast<float>(m.weights[k++]);
            }
            w.push_back(a);
            b.push_back(c);
        }
        reset_optimizer();
    }

    uav_core::Mlp to_mlp() const
    {
        uav_core::Mlp m;
        m.sizes = sizes;
        for (size_t l = 0; l < w.size(); ++l)
        {
            for (int j = 0; j < w[l].rows(); ++j)
            {
                for (int i = 0; i < w[l].cols(); ++i)
                {
                    m.weights.push_back(w[l](j, i));
                }
                m.weights.push_back(b[l](j));
            }
        }
        return m;
    }

    // 一列是一个样本
    const Matrix& forward(const Matrix& x)
    {
        layers.resize(w.size() + 1);
        layers[0] = x;
        for (size_t l = 0; l < w.size(); ++l)
        {
            layers[l + 1].noalias() = w[l] * layers[l];
            layers[l + 1].colwise() += b[l];
            if (l + 1 < w.size())
            {
                layers[l + 1] = layers[l + 1].array().tanh().matrix();
            }
        }
        return layers.back();
    }

    // error 是损失对输出的导数，已经除过样本数。算完梯度就更新一步
    void backward(const Matrix& error, float rate, float max_norm = 0.5F)
    {
        Matrix d = error;
        for (size_t l = w.size(); l-- > 0;)
        {
            gw[l].noalias() = d * layers[l].transpose();
            gb[l] = d.rowwise().sum();
            if (l > 0)
            {
                Matrix back = w[l].transpose() * d;
                d = (back.array() * (1.0F - layers[l].array().square())).matrix();
            }
        }
        float norm = 0.0F;
        for (size_t l = 0; l < w.size(); ++l)
        {
            norm += gw[l].squaredNorm() + gb[l].squaredNorm();
        }
        const float scale = std::min(1.0F, max_norm / (std::sqrt(norm) + 1e-6F));
        ++steps;
        const float c1 = 1.0F - std::pow(0.9F, static_cast<float>(steps)),
                    c2 = 1.0F - std::pow(0.999F, static_cast<float>(steps));
        for (size_t l = 0; l < w.size(); ++l)
        {
            adam(w[l], gw[l], mw[l], vw[l], scale, rate, c1, c2);
            adam(b[l], gb[l], mb[l], vb[l], scale, rate, c1, c2);
        }
    }

private:
    void reset_optimizer()
    {
        gw = mw = vw = w;
        gb = mb = vb = b;
        for (size_t l = 0; l < w.size(); ++l)
        {
            mw[l].setZero();
            vw[l].setZero();
            mb[l].setZero();
            vb[l].setZero();
        }
        steps = 0;
    }

    template <typename T>
    static void adam(T& x, const T& g, T& m, T& v, float scale, float rate, float c1, float c2)
    {
        m = 0.9F * m + 0.1F * scale * g;
        v = (0.999F * v.array() + 0.001F * (scale * g.array()).square()).matrix();
        x.array() -= rate * (m.array() / c1) / ((v.array() / c2).sqrt() + 1e-7F);
    }

    std::vector<int> sizes;
    std::vector<Matrix> w, gw, mw, vw, layers;
    std::vector<Vector> b, gb, mb, vb;
    long steps = 0;
};
} // namespace uav_rl_landing

#endif // UAV_RL_LANDING__NETWORK_HPP_
