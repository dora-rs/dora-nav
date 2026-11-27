// Copyright (c) 2020, Samsung Research America
// Copyright (c) 2020, Applied Electric Vehicles Pty Ltd
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.
//
// Modifications copyright (C) 2021 Bartosz Meglicki <meglickib@gmail.com>
//
// Modified for DORA_NAV hybrid_astar_dora (2026): namespace hybrid_astar; the analytic expansion uses
// ReedsShepp (reeds_shepp.h) instead of OMPL; Dubins removed; planning deadline and the analytic expansion's pose
// handling from navigation2 Humble. See PROVENANCE.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hybrid_astar
{

template<typename CostmapT, typename CollisionCheckerT>
AStarAlgorithm<CostmapT, CollisionCheckerT>::AStarAlgorithm(
  const MotionModel & motion_model,
  const SearchInfo & search_info)
: _traverse_unknown(true),
  _max_iterations(0),
  _max_planning_time(0),
  _x_size(0),
  _y_size(0),
  _search_info(search_info),
  _goal_coordinates(Coordinates()),
  _start(nullptr),
  _goal(nullptr),
  _motion_model(motion_model),
  _collision_checker(nullptr)
{
  _graph.reserve(100000);
}

template<typename CostmapT, typename CollisionCheckerT>
AStarAlgorithm<CostmapT, CollisionCheckerT>::~AStarAlgorithm()
{
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::initialize(
  const bool & allow_unknown,
  int & max_iterations,
  const int & max_on_approach_iterations,
  const double & max_planning_time)
{
  _traverse_unknown = allow_unknown;
  _max_iterations = max_iterations;
  _max_on_approach_iterations = max_on_approach_iterations;
  _max_planning_time = max_planning_time;
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::createGraph(
  const unsigned int & x_size,
  const unsigned int & y_size,
  const unsigned int & dim_3_size,
  CostmapT * & costmap)
{
  _costmap = costmap;
  _collision_checker = CollisionCheckerT(costmap);
  _collision_checker.setFootprint(_footprint, _is_radius_footprint);

  _dim3_size = dim_3_size;

  clearGraph();

  if (getSizeX() != x_size || getSizeY() != y_size) {
    _x_size = x_size;
    _y_size = y_size;
    NodeSE2::initMotionModel(_motion_model, _x_size, _y_size, _dim3_size, _search_info);
  }
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::setFootprint(typename CollisionCheckerT::Footprint footprint, bool use_radius)
{
  _footprint = footprint;
  _is_radius_footprint = use_radius;
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr AStarAlgorithm<CostmapT, CollisionCheckerT>::addToGraph(
  const unsigned int & index)
{
  return &(_graph.emplace(index, NodeSE2(index)).first->second);
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::setStart(
  const unsigned int & mx,
  const unsigned int & my,
  const unsigned int & dim_3)
{
  _start = addToGraph(NodeSE2::getIndex(mx, my, dim_3, getSizeX(), getSizeDim3()));
  _start->setPose(
    Coordinates(
      static_cast<float>(mx),
      static_cast<float>(my),
      static_cast<float>(dim_3)));
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::setGoal(
  const unsigned int & mx,
  const unsigned int & my,
  const unsigned int & dim_3)
{
  _goal = addToGraph(NodeSE2::getIndex(mx, my, dim_3, getSizeX(), getSizeDim3()));
  _goal_coordinates = NodeSE2::Coordinates(
    static_cast<float>(mx),
    static_cast<float>(my),
    static_cast<float>(dim_3));
  _goal->setPose(_goal_coordinates);

  NodeSE2::computeWavefrontHeuristic(
    _costmap,
    static_cast<unsigned int>(getStart()->pose.x),
    static_cast<unsigned int>(getStart()->pose.y),
    mx, my);
}

template<typename CostmapT, typename CollisionCheckerT>
bool AStarAlgorithm<CostmapT, CollisionCheckerT>::areInputsValid()
{
  // Check if graph was filled in
  if (_graph.empty()) {
    throw std::runtime_error("Failed to compute path, no costmap given.");
  }

  // Check if points were filled in
  if (!_start || !_goal) {
    throw std::runtime_error("Failed to compute path, no valid start or goal given.");
  }

  // Check if ending point is valid
  if (getToleranceHeuristic() < 0.001 &&
    !_goal->isNodeValid(_traverse_unknown, _collision_checker))
  {
    throw std::runtime_error("Failed to compute path, goal is occupied with no tolerance.");
  }

  // Check if starting point is valid
  if (!_start->isNodeValid(_traverse_unknown, _collision_checker)) {
    throw std::runtime_error("Starting point in lethal space! Cannot create feasible plan.");
  }

  return true;
}

template<typename CostmapT, typename CollisionCheckerT>
bool AStarAlgorithm<CostmapT, CollisionCheckerT>::createPath(
  CoordinateVector & path, int & iterations,
  const float & tolerance)
{
  std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::now();
  _tolerance = tolerance * NodeSE2::neutral_cost;
  _best_heuristic_node = {std::numeric_limits<float>::max(), 0};
  clearQueue();

  if (!areInputsValid()) {
    return false;
  }

  // 0) Add starting point to the open set
  addNode(0.0, getStart());
  getStart()->setAccumulatedCost(0.0);

  // Optimization: preallocate all variables
  NodePtr current_node = nullptr;
  NodePtr neighbor = nullptr;
  float g_cost = 0.0;
  NodeVector neighbors;
  int approach_iterations = 0;
  NeighborIterator neighbor_iterator;
  int analytic_iterations = 0;
  int closest_distance = std::numeric_limits<int>::max();

  // Given an index, return a node ptr reference if its collision-free and valid
  const unsigned int max_index = getSizeX() * getSizeY() * getSizeDim3();
  NodeGetter neighborGetter =
    [&, this](const unsigned int & index, NodePtr & neighbor_rtn) -> bool
    {
      if (index < 0 || index >= max_index) {
        return false;
      }

      neighbor_rtn = addToGraph(index);
      return true;
    };

  while (iterations < getMaxIterations() && !_queue.empty()) {
    // Check for planning timeout only on every Nth iteration
    if (iterations % _timing_interval == 0) {
      std::chrono::duration<double> planning_duration =
        std::chrono::duration_cast<std::chrono::duration<double>>(
        std::chrono::steady_clock::now() - start_time);
      if (static_cast<double>(planning_duration.count()) >= _max_planning_time) {
        return false;
      }
    }

    // 1) Pick Nbest from O s.t. min(f(Nbest)), remove from queue
    current_node = getNextNode();

    // We allow for nodes to be queued multiple times in case
    // shorter paths result in it, but we can visit only once
    if (current_node->wasVisited()) {
      continue;
    }

    iterations++;

    // 2) Mark Nbest as visited
    current_node->visited();

    // 2.a) Use an analytic expansion (if available) to generate a path
    // to the goal.
    NodePtr result = tryAnalyticExpansion(
      current_node, neighborGetter, analytic_iterations,
      closest_distance);
    if (result != nullptr) {
      current_node = result;
    }

    // 3) Check if we're at the goal, backtrace if required
    if (isGoal(current_node)) {
      return backtracePath(current_node, path);
    } else if (_best_heuristic_node.first < getToleranceHeuristic()) {
      // Optimization: Let us find when in tolerance and refine within reason
      approach_iterations++;
      if (approach_iterations > getOnApproachMaxIterations() ||
        iterations + 1 == getMaxIterations())
      {
        NodePtr node = &_graph.at(_best_heuristic_node.second);
        return backtracePath(node, path);
      }
    }

    // 4) Expand neighbors of Nbest not visited
    neighbors.clear();
    NodeSE2::getNeighbors(
      current_node, neighborGetter, _collision_checker, _traverse_unknown, neighbors);

    for (neighbor_iterator = neighbors.begin();
      neighbor_iterator != neighbors.end(); ++neighbor_iterator)
    {
      neighbor = *neighbor_iterator;

      // 4.1) Compute the cost to go to this node
      g_cost = getAccumulatedCost(current_node) + getTraversalCost(current_node, neighbor);

      // 4.2) If this is a lower cost than prior, we set this as the new cost and new approach
      if (g_cost < getAccumulatedCost(neighbor)) {
        neighbor->setAccumulatedCost(g_cost);
        neighbor->parent = current_node;

        // 4.3) If not in queue or visited, add it, `getNeighbors()` handles
        neighbor->queued();
        addNode(g_cost + getHeuristicCost(neighbor), neighbor);
      }
    }
  }

  return false;
}

template<typename CostmapT, typename CollisionCheckerT>
bool AStarAlgorithm<CostmapT, CollisionCheckerT>::isGoal(NodePtr & node)
{
  return node == getGoal();
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr AStarAlgorithm<CostmapT, CollisionCheckerT>::getAnalyticPath(
  const AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr & node,
  const AStarAlgorithm<CostmapT, CollisionCheckerT>::NodeGetter & node_getter)
{
  const NodeSE2::Coordinates & node_coords = node->pose;
  const SE2 from{node_coords.x, node_coords.y, node_coords.theta * node->motion_table.bin_size};
  // DORA_NAV: the pose of the goal node, which is where the path ends (as navigation2 Humble)
  const NodeSE2::Coordinates & goal_coords = _goal->pose;
  const SE2 to{goal_coords.x, goal_coords.y, goal_coords.theta * node->motion_table.bin_size};
  SE2 s;

  float d = node->motion_table.state_space->distance(from, to);
  NodePtr prev(node);
  // A move of sqrt(2) is guaranteed to be in a new cell
  static const float sqrt_2 = std::sqrt(2.);
  unsigned int num_intervals = std::floor(d / sqrt_2);

  // DORA_NAV: the node, its pose before this expansion, its pose on the curve (as navigation2 Humble)
  struct PossibleNode
  {
    NodePtr node;
    Coordinates initial, proposed;
  };
  std::vector<PossibleNode> possible_nodes;
  // We won't store this node or the goal. DORA_NAV: not (num_intervals - 1), which wraps to UINT_MAX when
  // the goal is closer than sqrt(2) cells and throws std::bad_alloc.
  possible_nodes.reserve(num_intervals);
  // DORA_NAV: every sampled node gets its pose before this expansion back; in reverse, so a node sampled twice
  // ends with its original pose
  auto restore_poses = [&possible_nodes]()
    {
      for (auto it = possible_nodes.rbegin(); it != possible_nodes.rend(); ++it) {
        it->node->setPose(it->initial);
      }
    };
  // Pre-allocate
  unsigned int index = 0;
  NodePtr next(nullptr);
  float angle = 0.0;
  Coordinates proposed_coordinates;
  // Don't generate the first point because we are already there!
  // And the last point is the goal, so ignore it too!
  for (float i = 1; i < num_intervals; i++) {
    s = node->motion_table.state_space->interpolate(from, to, i / num_intervals);
    angle = s.yaw / node->motion_table.bin_size;
    while (angle >= node->motion_table.num_angle_quantization_float) {
      angle -= node->motion_table.num_angle_quantization_float;
    }
    while (angle < 0.0) {
      angle += node->motion_table.num_angle_quantization_float;
    }
    // Turn the pose into a node, and check if it is valid
    index = NodeSE2::getIndex(
      static_cast<unsigned int>(s.x),
      static_cast<unsigned int>(s.y),
      static_cast<unsigned int>(angle));
    // Get the node from the graph
    if (node_getter(index, next)) {
      Coordinates initial_node_coords = next->pose;
      proposed_coordinates = {static_cast<float>(s.x), static_cast<float>(s.y), angle};
      next->setPose(proposed_coordinates);
      if (next->isNodeValid(_traverse_unknown, _collision_checker) && next != prev) {
        // Save the node, and its previous coordinates in case we need to abort
        possible_nodes.push_back({next, initial_node_coords, proposed_coordinates});
        prev = next;
      } else {
        next->setPose(initial_node_coords);
        restore_poses();
        return NodePtr(nullptr);
      }
    } else {
      // Abort
      restore_poses();
      return NodePtr(nullptr);
    }
  }
  // Legitimate path - set the parent relationships and poses. DORA_NAV (as navigation2 Humble): a node the search
  // has visited keeps its pose (it may be on the path being expanded from, even its origin), and the goal keeps the
  // goal's coordinates; upstream left both at a sample's pose.
  restore_poses();
  prev = node;
  for (const auto & p : possible_nodes) {
    const auto & n = p.node;
    if (!n->wasVisited() && n != _goal) {
      // Make sure this node has not been visited by the regular algorithm.
      // If it has been, there is the (slight) chance that it is in the path we are expanding
      // from, so we should skip it.
      // Skipping to the next node will still create a kinematically feasible path.
      n->parent = prev;
      n->setPose(p.proposed);
      n->visited();
      prev = n;
    }
  }
  if (_goal != prev) {
    _goal->parent = prev;
    _goal->visited();
  }
  return _goal;
}

template<typename CostmapT, typename CollisionCheckerT>
bool AStarAlgorithm<CostmapT, CollisionCheckerT>::backtracePath(NodePtr & node, CoordinateVector & path)
{
  if (!node->parent) {
    return false;
  }

  NodePtr current_node = node;

  while (current_node->parent) {
    path.push_back(current_node->pose);
    current_node = current_node->parent;
  }

  return path.size() > 1;
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr & AStarAlgorithm<CostmapT, CollisionCheckerT>::getStart()
{
  return _start;
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr & AStarAlgorithm<CostmapT, CollisionCheckerT>::getGoal()
{
  return _goal;
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr AStarAlgorithm<CostmapT, CollisionCheckerT>::getNextNode()
{
  NodeBasic<NodeSE2> node = _queue.top().second;
  _queue.pop();

  if (!node.graph_node_ptr->wasVisited()) {
    node.graph_node_ptr->pose = node.pose;
  }

  return node.graph_node_ptr;
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::addNode(const float cost, NodePtr & node)
{
  NodeBasic<NodeSE2> queued_node(node->getIndex());
  queued_node.pose = node->pose;
  queued_node.graph_node_ptr = node;
  _queue.emplace(cost, queued_node);
}

template<typename CostmapT, typename CollisionCheckerT>
float AStarAlgorithm<CostmapT, CollisionCheckerT>::getTraversalCost(
  NodePtr & current_node,
  NodePtr & new_node)
{
  return current_node->getTraversalCost(new_node);
}

template<typename CostmapT, typename CollisionCheckerT>
float & AStarAlgorithm<CostmapT, CollisionCheckerT>::getAccumulatedCost(NodePtr & node)
{
  return node->getAccumulatedCost();
}

template<typename CostmapT, typename CollisionCheckerT>
float AStarAlgorithm<CostmapT, CollisionCheckerT>::getHeuristicCost(const NodePtr & node)
{
  const Coordinates node_coords =
    NodeSE2::getCoords(node->getIndex(), getSizeX(), getSizeDim3());
  float heuristic = NodeSE2::getHeuristicCost(
    node_coords, _goal_coordinates);

  if (heuristic < _best_heuristic_node.first) {
    _best_heuristic_node = {heuristic, node->getIndex()};
  }

  return heuristic;
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::clearQueue()
{
  NodeQueue q;
  std::swap(_queue, q);
}

template<typename CostmapT, typename CollisionCheckerT>
void AStarAlgorithm<CostmapT, CollisionCheckerT>::clearGraph()
{
  Graph g;
  g.reserve(100000);
  std::swap(_graph, g);
}

template<typename CostmapT, typename CollisionCheckerT>
int & AStarAlgorithm<CostmapT, CollisionCheckerT>::getMaxIterations()
{
  return _max_iterations;
}

template<typename CostmapT, typename CollisionCheckerT>
int & AStarAlgorithm<CostmapT, CollisionCheckerT>::getOnApproachMaxIterations()
{
  return _max_on_approach_iterations;
}

template<typename CostmapT, typename CollisionCheckerT>
float & AStarAlgorithm<CostmapT, CollisionCheckerT>::getToleranceHeuristic()
{
  return _tolerance;
}

template<typename CostmapT, typename CollisionCheckerT>
unsigned int & AStarAlgorithm<CostmapT, CollisionCheckerT>::getSizeX()
{
  return _x_size;
}

template<typename CostmapT, typename CollisionCheckerT>
unsigned int & AStarAlgorithm<CostmapT, CollisionCheckerT>::getSizeY()
{
  return _y_size;
}

template<typename CostmapT, typename CollisionCheckerT>
unsigned int & AStarAlgorithm<CostmapT, CollisionCheckerT>::getSizeDim3()
{
  return _dim3_size;
}

template<typename CostmapT, typename CollisionCheckerT>
typename AStarAlgorithm<CostmapT, CollisionCheckerT>::NodePtr AStarAlgorithm<CostmapT, CollisionCheckerT>::tryAnalyticExpansion(
  const NodePtr & current_node, const NodeGetter & getter, int & analytic_iterations,
  int & closest_distance)
{
  if (_motion_model == MotionModel::REEDS_SHEPP) {
    // This must be a NodeSE2 node if we are using these motion models

    // See if we are closer and should be expanding more often
    const Coordinates node_coords =
      NodeSE2::getCoords(current_node->getIndex(), getSizeX(), getSizeDim3());
    closest_distance =
      std::min(
      closest_distance,
      static_cast<int>(NodeSE2::getHeuristicCost(
        node_coords,
        _goal_coordinates) / NodeSE2::neutral_cost)
      );
    // We want to expand at a rate of d/expansion_ratio,
    // but check to see if we are so close that we would be expanding every iteration
    // If so, limit it to the expansion ratio (rounded up)
    int desired_iterations = std::max(
      static_cast<int>(closest_distance / _search_info.analytic_expansion_ratio),
      static_cast<int>(std::ceil(_search_info.analytic_expansion_ratio))
    );
    // If we are closer now, we should update the target number of iterations to go
    analytic_iterations =
      std::min(analytic_iterations, desired_iterations);

    // Always run the expansion on the first run in case there is a
    // trivial path to be found
    if (analytic_iterations <= 0) {
      // Reset the counter, and try the analytic path expansion
      analytic_iterations = desired_iterations;
      return getAnalyticPath(current_node, getter);
    }
    analytic_iterations--;
  }
  // No valid motion model - return nullptr
  return NodePtr(nullptr);
}

}  // namespace hybrid_astar
