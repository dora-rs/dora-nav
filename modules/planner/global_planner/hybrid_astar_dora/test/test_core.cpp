// Hybrid-A* core (vendored from bmegli/hybrid-a-star, OMPL replaced by ReedsShepp) on a small costmap defined
// here: the core is duck-typed on the costmap and point types, so no nav_costmap is needed yet.
#include "a_star.hpp"
#include "collision_checker.hpp"
#include "reeds_shepp.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

using namespace hybrid_astar;

namespace
{
const double kPi = 3.14159265358979323846;
const unsigned int kBins = 72;
const float kRadiusCells = 38.0f;  // 1.9 m at 0.05 m

// Every cell free, 0.05 m cells, 100 x 100 (5 m x 5 m), origin (0, 0). Off the map is occupied.
class EmptyMap
{
public:
    static constexpr double UNKNOWN = 255;
    static constexpr double OCCUPIED = 254;
    static constexpr double INSCRIBED = 253;
    static constexpr double FREE = 0;

    static constexpr unsigned int kCells = 100;
    static constexpr double kRes = 0.05;

    unsigned int getSizeInCellsX() const { return kCells; }
    unsigned int getSizeInCellsY() const { return kCells; }

    double getCost(unsigned int mx, unsigned int my) const { return mx < kCells && my < kCells ? FREE : OCCUPIED; }
    // row-major: x = idx % width, y = idx / width
    double getCost(unsigned int idx) const { return getCost(idx % kCells, idx / kCells); }

    bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) const
    {
        if (wx < 0 || wy < 0)
            return false;
        mx = static_cast<unsigned int>(wx / kRes);
        my = static_cast<unsigned int>(wy / kRes);
        return mx < kCells && my < kCells;
    }

    void mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy) const
    {
        wx = (mx + 0.5) * kRes;
        wy = (my + 0.5) * kRes;
    }
};

// width x height, free, except a wall at column wall_x from row 0 up to (not including) row gap_y.
class WallMap
{
public:
    static constexpr double UNKNOWN = 255;
    static constexpr double OCCUPIED = 254;
    static constexpr double INSCRIBED = 253;
    static constexpr double FREE = 0;

    WallMap(unsigned int w, unsigned int h, unsigned int wall_x, unsigned int gap_y)
        : w_(w), h_(h), wall_x_(wall_x), gap_y_(gap_y)
    {
    }
    unsigned int getSizeInCellsX() const { return w_; }
    unsigned int getSizeInCellsY() const { return h_; }
    double getCost(unsigned int mx, unsigned int my) const
    {
        if (mx >= w_ || my >= h_)
            return OCCUPIED;
        return (mx == wall_x_ && my < gap_y_) ? OCCUPIED : FREE;
    }
    double getCost(unsigned int idx) const { return getCost(idx % w_, idx / w_); }

private:
    unsigned int w_, h_, wall_x_, gap_y_;
};

struct Point
{
    double x, y;
};

using Checker = GridCollisionChecker<EmptyMap, Point>;
using Planner = AStarAlgorithm<EmptyMap, Checker>;

SearchInfo searchInfo()
{
    SearchInfo info;
    info.minimum_turning_radius = kRadiusCells;
    info.non_straight_penalty = 1.2f;
    info.change_penalty = 1.0f;
    info.reverse_penalty = 2.0f;
    info.cost_penalty = 2.0f;
    info.analytic_expansion_ratio = 3.5f;
    return info;
}

// Distance between two heading bins on the circle of kBins bins.
double binDistance(double a, double b)
{
    double d = std::fmod(std::fabs(a - b), double(kBins));
    return std::min(d, kBins - d);
}

// One planner over one empty map, set up the way bmegli's examples/simple_example.cpp does it.
struct Search
{
    EmptyMap map;
    Planner a_star{MotionModel::REEDS_SHEPP, searchInfo()};

    Search()
    {
        int max_iterations = 10000;
        a_star.initialize(false, max_iterations, 1000);
        // Hunter SE outline (m) around the rear axle: the polygon (not radius) collision check
        a_star.setFootprint({{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}}, false);
        EmptyMap* m = &map;
        a_star.createGraph(map.getSizeInCellsX(), map.getSizeInCellsY(), kBins, m);
    }

    // Start and goal in cells and heading bins. The core gives the path goal-first and without the start node;
    // this returns it start-to-goal (still without the start).
    bool plan(unsigned int sx, unsigned int sy, unsigned int st, unsigned int gx, unsigned int gy, unsigned int gt,
              NodeSE2::CoordinateVector& path, int* iterations = nullptr)
    {
        a_star.setStart(sx, sy, st);
        a_star.setGoal(gx, gy, gt);
        int it = 0;
        path.clear();
        const bool found = a_star.createPath(path, it, 0.0f);
        std::reverse(path.begin(), path.end());
        if (iterations)
            *iterations = it;
        return found;
    }
};
}  // namespace

TEST(HybridCore, StraightLineFound)
{
    Search s;
    NodeSE2::CoordinateVector path;
    ASSERT_TRUE(s.plan(10, 50, 0, 80, 50, 0, path));
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(path.back().x, 80.0, 1e-3);
    EXPECT_NEAR(path.back().y, 50.0, 1e-3);
    for (const auto& c : path)
        EXPECT_LE(binDistance(c.theta, 0), 1.0) << "pose (" << c.x << ", " << c.y << ") theta bin " << c.theta;
}

TEST(HybridCore, GoalBehindIsReachedInReverse)
{
    Search s;
    NodeSE2::CoordinateVector path;
    int iterations = 0;
    ASSERT_TRUE(s.plan(60, 50, 0, 20, 50, 0, path, &iterations));
    // the first expansion's analytic (Reeds-Shepp) path reaches the goal: no motion primitives in between
    EXPECT_EQ(iterations, 1);
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(path.back().x, 20.0, 1e-3);
    float prev_x = 60.0f;
    for (const auto& c : path)
    {
        EXPECT_LT(c.x, prev_x) << "x does not decrease at (" << c.x << ", " << c.y << ")";
        // still facing +x while x decreases: reversing, not turned around
        EXPECT_LE(binDistance(c.theta, 0), 1.0) << "pose (" << c.x << ", " << c.y << ") theta bin " << c.theta;
        prev_x = c.x;
    }
}

TEST(HybridCore, HeuristicIsReedsSheppDistance)
{
    // Goal facing back: the Reeds-Shepp length (cells) exceeds the 70-cell wavefront, so the heuristic is
    // neutral_cost x Reeds-Shepp length.
    Search s;
    s.a_star.setStart(10, 50, 0);
    s.a_star.setGoal(80, 50, kBins / 2);
    const float h =
        NodeSE2::getHeuristicCost(NodeSE2::Coordinates(10, 50, 0), NodeSE2::Coordinates(80, 50, kBins / 2));
    const double rs = ReedsShepp(kRadiusCells).distance(SE2{10, 50, 0}, SE2{80, 50, kPi});
    ASSERT_GT(rs, 70.0);
    EXPECT_NEAR(h, NodeSE2::neutral_cost * rs, 1e-4 * rs);
}

TEST(HybridCore, GoalNextToStartDoesNotThrow)
{
    // Reeds-Shepp length 1 cell < sqrt(2): the analytic expansion has no intermediate poses. Upstream reserved
    // (num_intervals - 1) = UINT_MAX entries there and threw std::bad_alloc.
    Search s;
    NodeSE2::CoordinateVector path;
    EXPECT_NO_THROW(s.plan(50, 50, 0, 51, 50, 0, path));
}

// The wavefront offsets must follow each map's width: two maps of different widths in one process.
TEST(HybridCore, WavefrontFollowsMapWidth)
{
    SearchInfo info = searchInfo();
    unsigned int bins = kBins;
    auto wavefront_h = [&](WallMap& map)
    {
        unsigned int w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
        NodeSE2::initMotionModel(MotionModel::REEDS_SHEPP, w, h, bins, info);
        WallMap* m = &map;
        const unsigned int sx = 10, sy = 10, gx = 50, gy = 10;
        NodeSE2::computeWavefrontHeuristic(m, sx, sy, gx, gy);
        return NodeSE2::getHeuristicCost(NodeSE2::Coordinates(sx, sy, 0), NodeSE2::Coordinates(gx, gy, 0));
    };

    WallMap first(100, 100, 30, 55);   // 100 wide: sets the (formerly static) offsets
    WallMap second(60, 100, 30, 55);   // 60 wide, same wall: the path from (10,10) to (50,10) detours over row 55
    const float h_first = wavefront_h(first);
    const float h_second = wavefront_h(second);
    // the detour over the wall (8-connected) is about 90 cells, the straight Reeds-Shepp distance is 40
    EXPECT_GT(h_first, NodeSE2::neutral_cost * 80.0);
    EXPECT_GT(h_second, NodeSE2::neutral_cost * 80.0) << "wavefront on the 60-wide map used the 100-wide offsets";
    EXPECT_NEAR(h_second, h_first, 1e-3 * h_first);
}
