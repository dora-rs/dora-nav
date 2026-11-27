#include "reeds_shepp.h"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

using hybrid_astar::ReedsShepp;
using hybrid_astar::SE2;

namespace
{
const double kR = 1.9;
const double kPi = 3.14159265358979323846;

double wrap(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

std::vector<std::pair<SE2, SE2>> randomPairs()
{
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> pos(-3.0, 3.0), ang(-kPi, kPi);
    std::vector<std::pair<SE2, SE2>> v;
    for (int i = 0; i < 50; ++i)
    {
        SE2 a{pos(rng), pos(rng), ang(rng)}, b{pos(rng), pos(rng), ang(rng)};
        v.emplace_back(a, b);
    }
    return v;
}
}  // namespace

TEST(ReedsShepp, StraightAheadIsEuclidean)
{
    ReedsShepp rs(kR);
    SE2 a{0, 0, 0}, b{2, 0, 0};
    EXPECT_NEAR(rs.distance(a, b), 2.0, 1e-9);
    int dir = 0;
    SE2 m = rs.interpolate(a, b, 0.5, &dir);
    EXPECT_NEAR(m.x, 1.0, 1e-9);
    EXPECT_NEAR(m.y, 0.0, 1e-9);
    EXPECT_NEAR(m.yaw, 0.0, 1e-9);
    EXPECT_EQ(dir, 1);
}

TEST(ReedsShepp, StraightBackIsReverse)
{
    ReedsShepp rs(kR);
    SE2 a{0, 0, 0}, b{-1.5, 0, 0};
    EXPECT_NEAR(rs.distance(a, b), 1.5, 1e-9);
    int dir = 0;
    SE2 m = rs.interpolate(a, b, 0.5, &dir);
    EXPECT_NEAR(m.x, -0.75, 1e-9);
    EXPECT_EQ(dir, -1);
}

TEST(ReedsShepp, EndpointsMatch)
{
    ReedsShepp rs(kR);
    for (auto& [a, b] : randomPairs())
    {
        SE2 s = rs.interpolate(a, b, 0.0), e = rs.interpolate(a, b, 1.0);
        EXPECT_NEAR(s.x, a.x, 1e-6);
        EXPECT_NEAR(s.y, a.y, 1e-6);
        EXPECT_NEAR(wrap(s.yaw - a.yaw), 0.0, 1e-6);
        EXPECT_NEAR(e.x, b.x, 1e-6);
        EXPECT_NEAR(e.y, b.y, 1e-6);
        EXPECT_NEAR(wrap(e.yaw - b.yaw), 0.0, 1e-6);
    }
}

TEST(ReedsShepp, NeverShorterThanEuclidean)
{
    ReedsShepp rs(kR);
    for (auto& [a, b] : randomPairs())
        EXPECT_GE(rs.distance(a, b), std::hypot(b.x - a.x, b.y - a.y) - 1e-9);
}

TEST(ReedsShepp, Symmetric)
{
    ReedsShepp rs(kR);
    for (auto& [a, b] : randomPairs())
        EXPECT_NEAR(rs.distance(a, b), rs.distance(b, a), 1e-9);
}

TEST(ReedsShepp, CurvatureBounded)
{
    // ds is the arc length between samples (t is the arc-length fraction); a chord would be wrong across a cusp
    ReedsShepp rs(kR);
    const int N = 400;
    for (auto& [a, b] : randomPairs())
    {
        double ds = rs.distance(a, b) / N;
        SE2 prev = a;
        for (int i = 1; i <= N; ++i)
        {
            SE2 cur = rs.interpolate(a, b, double(i) / N);
            EXPECT_LE(std::fabs(wrap(cur.yaw - prev.yaw)) / ds, 1.0 / kR + 1e-3);
            prev = cur;
        }
    }
}

TEST(ReedsShepp, DirectionMatchesMotion)
{
    // away from cusps, dir must agree with the sign of the displacement along the heading
    ReedsShepp rs(kR);
    const int N = 400;
    int checked = 0;
    for (auto& [a, b] : randomPairs())
    {
        for (int i = 1; i < N; ++i)
        {
            int d0 = 0, d1 = 0;
            SE2 p = rs.interpolate(a, b, double(i) / N, &d0);
            SE2 q = rs.interpolate(a, b, double(i + 1) / N, &d1);
            if (d0 != d1)
                continue;  // a cusp lies between the samples
            double along = (q.x - p.x) * std::cos(p.yaw) + (q.y - p.y) * std::sin(p.yaw);
            ASSERT_GT(std::fabs(along), 1e-6);
            EXPECT_EQ(along > 0 ? 1 : -1, d0);
            ++checked;
        }
    }
    EXPECT_GT(checked, 10000);
}
