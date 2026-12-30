#ifndef UAV_CORE__MLP_HPP_
#define UAV_CORE__MLP_HPP_

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "uav_core/random.hpp"

/*
    小的全连接网络，隐藏层用 tanh，最后一层不加
    ---几千个参数，算一次几微秒，机载电脑上不用显卡，也不用装推理库
    ---存成文本：第一行是每层的大小，后面是权重
*/
namespace uav_core
{
class Mlp
{
public:
    Mlp() = default;

    Mlp(const std::vector<int>& layer_sizes, uint64_t seed, double last_scale = 0.01): sizes(layer_sizes)
    {
        Random r(seed);
        weights.resize(count());
        size_t k = 0;
        for (size_t l = 0; l + 1 < sizes.size(); ++l)
        {
            const bool last = l + 2 == sizes.size();
            const double s = (last ? last_scale : 1.0) / std::sqrt(static_cast<double>(sizes[l]));
            for (int j = 0; j < sizes[l + 1]; ++j)
            {
                for (int i = 0; i < sizes[l]; ++i)
                {
                    weights[k++] = r.gauss(s);
                }
                weights[k++] = 0.0; // 偏置
            }
        }
    }

    size_t count() const
    {
        size_t n = 0;
        for (size_t l = 0; l + 1 < sizes.size(); ++l)
        {
            n += static_cast<size_t>(sizes[l] + 1) * sizes[l + 1];
        }
        return n;
    }

    std::vector<double> forward(const std::vector<double>& in) const
    {
        std::vector<double> x = in;
        size_t k = 0;
        for (size_t l = 0; l + 1 < sizes.size(); ++l)
        {
            std::vector<double> y(sizes[l + 1]);
            const bool last = l + 2 == sizes.size();
            for (int j = 0; j < sizes[l + 1]; ++j)
            {
                double s = 0.0;
                for (int i = 0; i < sizes[l]; ++i)
                {
                    s += weights[k++] * x[i];
                }
                s += weights[k++];
                y[j] = last ? s : std::tanh(s);
            }
            x.swap(y);
        }
        return x;
    }

    void save(const std::string& path, const std::string& title) const
    {
        std::ofstream f(path);
        f << "# " << title << "\n";
        for (size_t i = 0; i < sizes.size(); ++i)
        {
            f << (i ? " " : "") << sizes[i];
        }
        f << "\n";
        f.precision(7);
        for (size_t i = 0; i < weights.size(); ++i)
        {
            f << weights[i] << ((i + 1) % 12 == 0 ? "\n" : " ");
        }
        f << "\n";
    }

    static Mlp load(const std::string& path)
    {
        std::ifstream f(path);
        if (!f)
        {
            throw std::runtime_error("打不开网络文件 " + path);
        }
        std::string line;
        do
        {
            std::getline(f, line);
        } while (f && (line.empty() || line[0] == '#'));
        Mlp m;
        std::istringstream head(line);
        for (int n = 0; head >> n;)
        {
            m.sizes.push_back(n);
        }
        m.weights.resize(m.count());
        for (auto& w : m.weights)
        {
            if (!(f >> w))
            {
                throw std::runtime_error("网络文件不完整 " + path);
            }
        }
        return m;
    }

    std::vector<int> sizes;
    std::vector<double> weights;
};
} // namespace uav_core

#endif // UAV_CORE__MLP_HPP_
