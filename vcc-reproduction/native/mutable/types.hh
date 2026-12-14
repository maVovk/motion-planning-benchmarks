#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>
#include <vamp/vector.hh>
#include <vamp/collision/math.hh>

namespace mutable_cloud
{
using vamp::collision::Point;
using Id = std::uint64_t;
struct Record
{
    Point xyz;
    Id id;
    bool operator==(const Record &other) const { return xyz == other.xyz && id == other.id; }
};
using Cloud = std::vector<Record>;
using Points = std::vector<Point>;
struct Delta { Cloud erase, insert; };
struct Sphere { Point center; float radius; };

inline void require(bool condition, std::string_view message)
{
    if (!condition)
        throw std::runtime_error(std::string(message));
}

inline float squared(float x) { return x * x; }
inline float distance2(const Point &a, const Point &b)
{
    return squared(a[0] - b[0]) + squared(a[1] - b[1]) + squared(a[2] - b[2]);
}

struct Box
{
    static constexpr float inf = std::numeric_limits<float>::infinity();
    Point lo{inf, inf, inf}, hi{-inf, -inf, -inf};

    static Box all() { return {{-inf, -inf, -inf}, {inf, inf, inf}}; }

    void include(const Box &other)
    {
        for (int d = 0; d < 3; ++d)
        {
            lo[d] = std::min(lo[d], other.lo[d]);
            hi[d] = std::max(hi[d], other.hi[d]);
        }
    }

    void include(const Point &p) { include({p, p}); }

    float distance2(const Point &p) const
    {
        Point gap;
        for (int d = 0; d < 3; ++d)
            gap[d] = std::max({lo[d] - p[d], p[d] - hi[d], 0.f});
        return squared(gap[0]) + squared(gap[1]) + squared(gap[2]);
    }

    double separation2(const Box &other) const
    {
        // Only subtract separated endpoints; unbounded cells can overlap.
        double sum = 0;
        for (int d = 0; d < 3; ++d)
        {
            if (hi[d] < other.lo[d])
                sum += squared_gap(hi[d], other.lo[d]);
            else if (other.hi[d] < lo[d])
                sum += squared_gap(other.hi[d], lo[d]);
        }
        return sum;
    }

private:
    static double squared_gap(float a, float b)
    {
        const double gap = double(a) - b;
        return gap * gap;
    }
};

inline bool brute(const Points &cloud, const Sphere &sphere, float point_radius)
{
    const auto threshold = squared(sphere.radius + point_radius);
    return std::any_of(cloud.begin(), cloud.end(), [&](const Point &p) {
        return distance2(p, sphere.center) <= threshold;
    });
}
}
