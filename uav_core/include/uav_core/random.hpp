#ifndef UAV_CORE__RANDOM_HPP_
#define UAV_CORE__RANDOM_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

/*
    随机数。标准库的正态分布在不同编译器上结果不一样，测试要能重现，所以自己写
*/
namespace uav_core
{
class Random
{
public:
    explicit Random(uint64_t seed = 1): state(seed * 0x9E3779B97F4A7C15ULL + 0x1234567ULL)
    {
        next();
        next();
    }

    uint64_t next()
    {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state * 0x2545F4914F6CDD1DULL;
    }

    double uniform(double lo = 0.0, double hi = 1.0)
    {
        return lo + (hi - lo) * (static_cast<double>(next() >> 11) / 9007199254740992.0);
    }

    double gauss(double sigma = 1.0)
    {
        const double u = std::max(1e-12, uniform()), v = uniform();
        return sigma * std::sqrt(-2.0 * std::log(u)) * std::cos(6.283185307179586 * v);
    }

    int integer(int n)
    {
        return n <= 1 ? 0 : static_cast<int>(next() % static_cast<uint64_t>(n));
    }

    bool chance(double p)
    {
        return uniform() < p;
    }

private:
    uint64_t state;
};
} // namespace uav_core

#endif // UAV_CORE__RANDOM_HPP_
