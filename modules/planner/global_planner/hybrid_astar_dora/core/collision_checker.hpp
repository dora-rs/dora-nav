// Copyright (c) 2020, Samsung Research America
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
// Modified for DORA_NAV hybrid_astar_dora (2026): namespace hybrid_astar (was nav2_smac_planner; base class
// from fcc); footprint_collision_checker.hpp included from this directory. The polygon check also rejects a
// collision cell inside the footprint (InteriorCells), not only on its outline.
// Include guard renamed to match. See PROVENANCE.md.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "footprint_collision_checker.hpp"
#include "line_iterator.hpp"
#include "constants.hpp"

#ifndef HYBRID_ASTAR__COLLISION_CHECKER_HPP_
#define HYBRID_ASTAR__COLLISION_CHECKER_HPP_

namespace hybrid_astar
{

/**
 * @class hybrid_astar::GridCollisionChecker
 * @brief A costmap grid collision checker
 */
template<typename CostmapT, typename PointT>
class GridCollisionChecker
  : public FootprintCollisionChecker<CostmapT, PointT>
{
public:
  typedef typename FootprintCollisionChecker<CostmapT, PointT>::Footprint Footprint;

  /**
   * @brief A constructor for hybrid_astar::GridCollisionChecker
   * @param costmap The costmap to collision check against
   */
  GridCollisionChecker(CostmapT *costmap)
  : FootprintCollisionChecker<CostmapT, PointT>(costmap),
    cells_(std::make_shared<InteriorCells>())
  {
  }

  /**
   * @brief DORA_NAV: a new costmap also drops the interior cell tables built from the old one
   */
  void setCostmap(CostmapT *costmap)
  {
    FootprintCollisionChecker<CostmapT, PointT>::setCostmap(costmap);
    cells_ = std::make_shared<InteriorCells>();
  }

  /**
   * @brief Set the footprint to use with collision checker
   * @param footprint The footprint to collision check against
   * @param radius Whether or not the footprint is a circle and use radius collision checking
   */
  void setFootprint(const typename FootprintCollisionChecker<CostmapT, PointT>::Footprint &footprint, const bool &radius)
  {
    unoriented_footprint_ = footprint;
    footprint_is_radius_ = radius;
  }

  /**
   * @brief Check if in collision with costmap and footprint at pose
   * @param x X coordinate of pose to check against
   * @param y Y coordinate of pose to check against
   * @param theta Angle of pose to check against
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   *
   * DORA_NAV: a polygon footprint collides when a cell under it is a collision cell (lethal; unknown too unless
   * traverse_unknown): a cell of its outline (the upstream check) or a cell whose centre lies inside the polygon.
   * Upstream checked the outline only, so an obstacle smaller than the polygon could sit inside it (a motion
   * primitive steps over it). With traverse_unknown an unknown outline cell no longer hides a lethal one. getCost()
   * is still the outline's cost (the search's cell cost is unchanged).
   */
  bool inCollision(
    const float & x,
    const float & y,
    const float & theta,
    const bool & traverse_unknown)
  {
    // Assumes setFootprint already set
    double wx, wy;
    this->costmap_->mapToWorld(static_cast<double>(x), static_cast<double>(y), wx, wy);

    if (!footprint_is_radius_) {
      // if footprint, then we check for the footprint's points
      // DORA_NAV: oriented once (as footprintCostAtPose does it) for the outline and the interior
      const Footprint & oriented = orient(wx, wy, static_cast<double>(theta));
      footprint_cost_ = this->footprintCost(oriented);
      if (traverse_unknown && footprint_cost_ == CostmapT::UNKNOWN) {
        // upstream returned false (not in collision) here
        if (outlineHasLethal(oriented)) {
          return true;
        }
      } else if (footprint_cost_ >= CostmapT::OCCUPIED) {
        // if occupied or unknown and not to traverse unknown space
        return true;
      }
      return interiorCollides(oriented, traverse_unknown);
    } else {
      // if radius, then we can check the center of the cost assuming inflation is used
      footprint_cost_ = this->costmap_->getCost(
        static_cast<unsigned int>(x), static_cast<unsigned int>(y));

      if (traverse_unknown && footprint_cost_ == CostmapT::UNKNOWN) {
        return false;
      }

      // if occupied or unknown and not to traverse unknown space
      return footprint_cost_ >= CostmapT::INSCRIBED;
    }
  }

  /**
   * @brief Get cost at footprint pose in costmap
   * @return the cost at the pose in costmap
   */
  float getCost()
  {
    // Assumes inCollision called prior
    return static_cast<float>(footprint_cost_);
  }

protected:
  /**
   * DORA_NAV: the collision cells for the interior check, built on first use from the costmap's costs and shared by
   * this checker's copies (the core passes the checker by value). For each traverse_unknown setting a summed-area
   * table of the collision cells, so the cells of a rectangle or of a row span are counted in O(1). It assumes the
   * costmap does not change while the checker and its copies live (the adapter makes a new checker per plan, the
   * core one per createGraph).
   */
  struct InteriorCells
  {
    unsigned int w = 0, h = 0;
    bool built[2] = {false, false};  // [traverse_unknown]
    std::vector<uint32_t> sum[2];    // (w + 1) x (h + 1): sum[j * (w + 1) + i] = collision cells with x < i, y < j
    double u0 = 0, v0 = 0, du = 1, dv = 1;  // world -> cell index: u = (wx - u0) / du, cell i's centre at u = i
    Footprint oriented;              // scratch, reused
    std::vector<double> u, v, cross;
  };

  const Footprint & orient(double x, double y, double theta)
  {
    // the vertices exactly as footprintCostAtPose computes them
    double cos_th = cos(theta);
    double sin_th = sin(theta);
    Footprint & oriented = cells_->oriented;
    oriented.resize(unoriented_footprint_.size());
    for (unsigned int i = 0; i < unoriented_footprint_.size(); ++i) {
      oriented[i].x = x + (unoriented_footprint_[i].x * cos_th - unoriented_footprint_[i].y * sin_th);
      oriented[i].y = y + (unoriented_footprint_[i].x * sin_th + unoriented_footprint_[i].y * cos_th);
    }
    return oriented;
  }

  // a lethal cell on the outline (the cells footprintCost visits); every vertex is on the map
  bool outlineHasLethal(const Footprint & oriented)
  {
    for (size_t a = 0, b = oriented.size() - 1; a < oriented.size(); b = a++) {
      unsigned int x0, y0, x1, y1;
      if (!this->worldToMap(oriented[b].x, oriented[b].y, x0, y0) ||
        !this->worldToMap(oriented[a].x, oriented[a].y, x1, y1))
      {
        return true;
      }
      for (LineIterator line(x0, y0, x1, y1); line.isValid(); line.advance()) {
        if (this->pointCost(line.getX(), line.getY()) == CostmapT::OCCUPIED) {
          return true;
        }
      }
    }
    return false;
  }

  const std::vector<uint32_t> & collisionTable(bool traverse_unknown)
  {
    InteriorCells & c = *cells_;
    const int k = traverse_unknown ? 1 : 0;
    if (!c.built[k]) {
      c.w = this->costmap_->getSizeInCellsX();
      c.h = this->costmap_->getSizeInCellsY();
      double x0, y0, x1, y1;  // centres of cells (0, 0) and (1, 1)
      this->costmap_->mapToWorld(0.5, 0.5, x0, y0);
      this->costmap_->mapToWorld(1.5, 1.5, x1, y1);
      c.u0 = x0;
      c.v0 = y0;
      c.du = x1 - x0;
      c.dv = y1 - y0;
      std::vector<uint32_t> & s = c.sum[k];
      const size_t stride = c.w + 1;
      s.assign(stride * (c.h + 1), 0);
      for (unsigned int j = 0; j < c.h; ++j) {
        uint32_t row = 0;
        for (unsigned int i = 0; i < c.w; ++i) {
          const double cost = this->costmap_->getCost(i, j);
          row += (cost == CostmapT::OCCUPIED || (!traverse_unknown && cost == CostmapT::UNKNOWN)) ? 1 : 0;
          s[(j + 1) * stride + i + 1] = s[j * stride + i + 1] + row;
        }
      }
      c.built[k] = true;
    }
    return c.sum[k];
  }

  // collision cells in columns i0..i1, rows j0..j1 (inclusive, on the map)
  uint32_t count(const std::vector<uint32_t> & s, int i0, int i1, int j0, int j1) const
  {
    const size_t stride = cells_->w + 1;
    return s[(j1 + 1) * stride + i1 + 1] - s[j0 * stride + i1 + 1] - s[(j1 + 1) * stride + i0] + s[j0 * stride + i0];
  }

  // a collision cell whose centre lies inside the polygon (even-odd rule, a centre on an edge counts): the cells of
  // its bounding box first (none: free), then each row's spans
  bool interiorCollides(const Footprint & oriented, bool traverse_unknown)
  {
    const std::vector<uint32_t> & s = collisionTable(traverse_unknown);
    InteriorCells & c = *cells_;
    const size_t n = oriented.size();
    c.u.resize(n);
    c.v.resize(n);
    double umin = std::numeric_limits<double>::max(), umax = -umin, vmin = umin, vmax = -umin;
    for (size_t k = 0; k < n; ++k) {
      c.u[k] = (oriented[k].x - c.u0) / c.du;
      c.v[k] = (oriented[k].y - c.v0) / c.dv;
      umin = std::min(umin, c.u[k]);
      umax = std::max(umax, c.u[k]);
      vmin = std::min(vmin, c.v[k]);
      vmax = std::max(vmax, c.v[k]);
    }
    const int i0 = std::max(0, static_cast<int>(std::ceil(umin)));
    const int i1 = std::min(static_cast<int>(c.w) - 1, static_cast<int>(std::floor(umax)));
    const int j0 = std::max(0, static_cast<int>(std::ceil(vmin)));
    const int j1 = std::min(static_cast<int>(c.h) - 1, static_cast<int>(std::floor(vmax)));
    if (i0 > i1 || j0 > j1 || count(s, i0, i1, j0, j1) == 0) {
      return false;
    }
    for (int j = j0; j <= j1; ++j) {
      c.cross.clear();
      for (size_t a = 0, b = n - 1; a < n; b = a++) {
        if ((c.v[a] <= j) != (c.v[b] <= j)) {
          c.cross.push_back(c.u[b] + (j - c.v[b]) * (c.u[a] - c.u[b]) / (c.v[a] - c.v[b]));
        }
      }
      std::sort(c.cross.begin(), c.cross.end());
      for (size_t k = 0; k + 1 < c.cross.size(); k += 2) {
        const int a = std::max(i0, static_cast<int>(std::ceil(c.cross[k])));
        const int b = std::min(i1, static_cast<int>(std::floor(c.cross[k + 1])));
        if (a <= b && count(s, a, b, j, j) > 0) {
          return true;
        }
      }
    }
    return false;
  }

  typename FootprintCollisionChecker<CostmapT, PointT>::Footprint unoriented_footprint_;
  double footprint_cost_;
  bool footprint_is_radius_;
  std::shared_ptr<InteriorCells> cells_;  // DORA_NAV
};

}  // namespace hybrid_astar

#endif  // HYBRID_ASTAR__COLLISION_CHECKER_HPP_
