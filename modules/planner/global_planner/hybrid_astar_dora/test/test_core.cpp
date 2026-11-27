// Hybrid-A* core (vendored from bmegli/hybrid-a-star, OMPL replaced by ReedsShepp) on a small costmap defined
// here: the core is duck-typed on the costmap and point types, so no nav_costmap is needed yet.
#include "a_star.hpp"
#include "collision_checker.hpp"
#include "reeds_shepp.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <unordered_map>
#include <utility>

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
        a_star.initialize(false, max_iterations, 1000, 5.0);
        // a 0.82 x 0.64 m test outline (m) around the rear axle: the polygon (not radius) collision check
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

// The wavefront starts at the goal's cell and expands only from cells below INSCRIBED. With the goal in the start's
// own cell and that cell not expanding (here a wall cell), upstream's `while (!q.empty() || idx == start_index)` kept
// looping after the only cell was popped and popped the empty queue (undefined behaviour, a segfault).
TEST(HybridCore, WavefrontGoalInNonExpandingStartCell)
{
    SearchInfo info = searchInfo();
    unsigned int width = 100, height = 100, bins = kBins;
    WallMap map(width, height, 30, 55);  // (30, 10) is a wall cell
    NodeSE2::initMotionModel(MotionModel::REEDS_SHEPP, width, height, bins, info);
    WallMap* m = &map;
    NodeSE2::computeWavefrontHeuristic(m, 30, 10, 30, 10);
    // nothing expanded from the goal's cell: its neighbour has no wavefront value, so its heuristic is the
    // Reeds-Shepp distance (1 cell, in reverse)
    const float h = NodeSE2::getHeuristicCost(NodeSE2::Coordinates(31, 10, 0), NodeSE2::Coordinates(30, 10, 0));
    EXPECT_NEAR(h, NodeSE2::neutral_cost * 1.0, 1e-4);
}

namespace
{
// The analytic expansion from a visited origin node at (50, 50, bin 0) towards (gx, gy, gt), on a graph of its own
// (the getter); the goal's index gives the planner's own goal node, as the search's graph does.
struct Expansion
{
    Search s;
    std::unordered_map<unsigned int, NodeSE2> graph;  // node pointers stay valid as it grows
    NodeSE2* origin = nullptr;
    NodeSE2* result = nullptr;

    Expansion(unsigned int gx, unsigned int gy, unsigned int gt)
    {
        s.a_star.setStart(50, 50, 0);
        s.a_star.setGoal(gx, gy, gt);
        const unsigned int goal_index = NodeSE2::getIndex(gx, gy, gt);
        NodeSE2* goal = s.a_star.getGoal();
        Planner::NodeGetter getter = [&, goal_index, goal](const unsigned int& index, NodeSE2*& node)
        {
            node = index == goal_index ? goal : &graph.emplace(index, NodeSE2(index)).first->second;
            return true;
        };
        getter(NodeSE2::getIndex(50, 50, 0), origin);
        origin->setPose(NodeSE2::Coordinates(50, 50, 0));
        origin->visited();
        result = s.a_star.getAnalyticPath(origin, getter);
    }

    // parent steps from the result back to the origin, or -1 (no origin within 100 steps: a cycle or a broken chain)
    int stepsToOrigin() const
    {
        const NodeSE2* n = result;
        for (int steps = 0; steps < 100 && n != nullptr; ++steps, n = n->parent)
            if (n == origin)
                return steps;
        return -1;
    }
};
}  // namespace

// The analytic expansion puts each sample's pose on the node it falls in. A node the search has visited is not taken
// into the path and must keep its pose: here the expansion's own origin, which the curve to (58, 51, bin 1) re-enters
// (same cell and heading bin) at its second sample. Upstream left the origin at that sample's pose, which put a
// spurious back-and-forth into the path through it.
TEST(HybridCore, AnalyticExpansionKeepsVisitedPoses)
{
    Expansion e(58, 51, 1);
    ASSERT_NE(e.result, nullptr);
    EXPECT_FLOAT_EQ(e.origin->pose.x, 50.0f);
    EXPECT_FLOAT_EQ(e.origin->pose.y, 50.0f);
    EXPECT_FLOAT_EQ(e.origin->pose.theta, 0.0f);
    EXPECT_GE(e.stepsToOrigin(), 3);
}

// The curve to (34, 47, bin 0) passes through the goal's own cell and heading bin two samples before its end. The
// goal stays the end of the path, at the goal's coordinates; upstream chained the goal node there and then made it
// the parent of a later sample, a parent cycle that backtracePath never leaves.
TEST(HybridCore, AnalyticExpansionThroughGoalCellEndsAtGoal)
{
    Expansion e(34, 47, 0);
    ASSERT_NE(e.result, nullptr);
    EXPECT_EQ(e.result, e.s.a_star.getGoal());
    EXPECT_GE(e.stepsToOrigin(), 3);
    EXPECT_FLOAT_EQ(e.result->pose.x, 34.0f);
    EXPECT_FLOAT_EQ(e.result->pose.y, 47.0f);
    EXPECT_FLOAT_EQ(e.result->pose.theta, 0.0f);
}

// The reverse penalty is on the step that moves in reverse: the child's motion primitive (3-5), as navigation2
// Humble's node_hybrid.cpp. Upstream took the parent's, so a reversing step cost nothing extra and the forward step
// after it paid instead.
TEST(HybridCore, ReversePenaltyOnTheReversingStep)
{
    Search s;  // motion table from searchInfo(): reverse_penalty 2
    Checker checker(&s.map);
    checker.setFootprint({{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}}, false);
    auto node = [&](unsigned int primitive)
    {
        NodeSE2 n(0);
        n.setPose(NodeSE2::Coordinates(50, 50, 0));
        EXPECT_TRUE(n.isNodeValid(false, checker));  // its cell cost: 0 on the empty map
        n.setMotionPrimitiveIndex(primitive);
        return n;
    };
    NodeSE2 forward = node(0), reverse = node(3);  // straight primitives: no turning penalties
    const float straight = static_cast<float>(NodeSE2::neutral_cost);
    EXPECT_FLOAT_EQ(forward.getTraversalCost(&reverse), 2.0f * straight);  // forward, then a reversing step
    EXPECT_FLOAT_EQ(reverse.getTraversalCost(&forward), straight);         // reversing, then a forward step
    EXPECT_FLOAT_EQ(reverse.getTraversalCost(&reverse), 2.0f * straight);
    EXPECT_FLOAT_EQ(forward.getTraversalCost(&forward), straight);
}

namespace
{
// EmptyMap's frame (100 x 100 cells of 0.05 m, origin (0, 0); mapToWorld gives the cell centre) with chosen cells
// set to a cost.
class CellMap : public EmptyMap
{
public:
    std::map<std::pair<unsigned int, unsigned int>, double> cells;
    double getCost(unsigned int mx, unsigned int my) const
    {
        const auto it = cells.find({mx, my});
        return it != cells.end() ? it->second : EmptyMap::getCost(mx, my);
    }
    double getCost(unsigned int idx) const { return getCost(idx % kCells, idx / kCells); }
};

// The test outline at cell (50, 50), heading 0: x in [2.375, 3.195], y in [2.205, 2.845] (m). Its outline cells are
// columns 47 and 63, rows 44 and 56.
bool collides(CellMap& map, bool traverse_unknown, float* cost = nullptr)
{
    GridCollisionChecker<CellMap, Point> checker(&map);
    checker.setFootprint({{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}}, false);
    const bool hit = checker.inCollision(50.0f, 50.0f, 0.0f, traverse_unknown);
    if (cost)
        *cost = checker.getCost();
    return hit;
}
}  // namespace

// A pose collides when a lethal cell is under the footprint: on its outline (upstream) or inside it, touching no
// edge. Upstream checked the outline only, so a small obstacle inside the polygon was not a collision.
TEST(HybridCore, FootprintCollidesWithObstacleInside)
{
    CellMap map;
    float cost = -1;
    EXPECT_FALSE(collides(map, false, &cost));
    EXPECT_FLOAT_EQ(cost, 0.0f);

    map.cells = {{{55, 50}, EmptyMap::OCCUPIED}};  // 0.25 m ahead of the rear axle, 6 cells from every edge
    EXPECT_TRUE(collides(map, false));
    EXPECT_TRUE(collides(map, true));

    map.cells = {{{62, 55}, EmptyMap::OCCUPIED}};  // inside, next to the front-left corner's outline cells
    EXPECT_TRUE(collides(map, false));

    map.cells = {{{63, 50}, EmptyMap::OCCUPIED}};  // on the outline (the front edge)
    EXPECT_TRUE(collides(map, false));

    map.cells = {{{64, 50}, EmptyMap::OCCUPIED}};  // just outside the front edge: free, and the outline's cost
    EXPECT_FALSE(collides(map, false, &cost));
    EXPECT_FLOAT_EQ(cost, 0.0f);

    map.cells = {{{55, 50}, EmptyMap::INSCRIBED}};  // a high cost inside is no collision; the cost stays the outline's
    EXPECT_FALSE(collides(map, false, &cost));
    EXPECT_FLOAT_EQ(cost, 0.0f);
}

// Unknown cells count wherever they count on the outline: inside the polygon too unless unknown is traversed. With
// traverse_unknown an unknown outline cell does not hide a lethal one (upstream: max cost UNKNOWN -> free).
TEST(HybridCore, FootprintUnknownInsideAndHiddenLethal)
{
    CellMap map;
    map.cells = {{{55, 50}, EmptyMap::UNKNOWN}};
    EXPECT_TRUE(collides(map, false));
    EXPECT_FALSE(collides(map, true));

    map.cells = {{{63, 50}, EmptyMap::UNKNOWN}, {{63, 52}, EmptyMap::OCCUPIED}};  // both on the front edge
    EXPECT_TRUE(collides(map, true));
    EXPECT_TRUE(collides(map, false));

    map.cells = {{{63, 50}, EmptyMap::UNKNOWN}};  // only unknown on the outline: free when traversed
    EXPECT_FALSE(collides(map, true));
}
