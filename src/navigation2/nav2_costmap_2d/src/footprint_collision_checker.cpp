// Copyright (c) 2019 Intel Corporation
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
// limitations under the License.
//
// Modified by: Shivang Patel (shivaang14@gmail.com)

#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>

#include "nav2_costmap_2d/footprint_collision_checker.hpp"

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/exceptions.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/line_iterator.hpp"

using namespace std::chrono_literals;

namespace nav2_costmap_2d
{

template<typename CostmapT>
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker()
: costmap_(nullptr)
{
}

template<typename CostmapT>
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker(
  CostmapT costmap)
: costmap_(costmap)
{
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::footprintCost(const Footprint footprint)
{
  // Check occupied cells intersecting the complete polygon, not just its
  // rasterized outline. Keep lethal and unknown separate: 255 must never hide 254.
  if (footprint.size() < 3 || !costmap_) {
    return static_cast<double>(LETHAL_OBSTACLE);
  }
  unsigned int min_x = std::numeric_limits<unsigned int>::max();
  unsigned int min_y = min_x, max_x = 0, max_y = 0;
  for (const auto & p : footprint) {
    unsigned int mx, my;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !worldToMap(p.x, p.y, mx, my)) {
      return static_cast<double>(LETHAL_OBSTACLE);
    }
    min_x = std::min(min_x, mx); max_x = std::max(max_x, mx);
    min_y = std::min(min_y, my); max_y = std::max(max_y, my);
  }

  const double half = costmap_->getResolution() * 0.5;
  // Segment / closed cell rectangle intersection (slab clipping).
  const auto edge_intersects = [](const auto & a, const auto & b,
      double left, double right, double bottom, double top) {
      double lo = 0.0, hi = 1.0;
      const auto clip = [&lo, &hi](double start, double delta, double low, double high) {
          if (delta == 0.0) {return start >= low && start <= high;}
          double t0 = (low - start) / delta, t1 = (high - start) / delta;
          if (t0 > t1) {std::swap(t0, t1);}
          lo = std::max(lo, t0); hi = std::min(hi, t1);
          return lo <= hi;
        };
      return clip(a.x, b.x - a.x, left, right) &&
             clip(a.y, b.y - a.y, bottom, top);
    };

  double max_cost = 0.0;
  bool unknown = false;
  for (unsigned int y = min_y; y <= max_y; ++y) {
    for (unsigned int x = min_x; x <= max_x; ++x) {
      const auto cost = costmap_->getCost(x, y);
      if (cost == FREE_SPACE) {continue;}
      double wx, wy;
      costmap_->mapToWorld(x, y, wx, wy);
      bool inside = false, intersects = false;
      for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
        const auto & a = footprint[j];
        const auto & b = footprint[i];
        if (edge_intersects(a, b, wx - half, wx + half, wy - half, wy + half)) {
          intersects = true;
          break;
        }
        if ((a.y > wy) != (b.y > wy) &&
          wx < a.x + (wy - a.y) * (b.x - a.x) / (b.y - a.y))
        {
          inside = !inside;
        }
      }
      if (!inside && !intersects) {continue;}
      if (cost == LETHAL_OBSTACLE) {return static_cast<double>(LETHAL_OBSTACLE);}
      if (cost == NO_INFORMATION) {unknown = true;}
      else {max_cost = std::max(max_cost, static_cast<double>(cost));}
    }
  }
  return unknown ? static_cast<double>(NO_INFORMATION) : max_cost;
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::lineCost(int x0, int x1, int y0, int y1) const
{
  double line_cost = 0.0;
  double point_cost = -1.0;

  for (nav2_util::LineIterator line(x0, y0, x1, y1); line.isValid(); line.advance()) {
    point_cost = pointCost(line.getX(), line.getY());   // Score the current point

    // if in collision, no need to continue
    if (point_cost == static_cast<double>(LETHAL_OBSTACLE)) {
      return point_cost;
    }

    if (line_cost < point_cost) {
      line_cost = point_cost;
    }
  }

  return line_cost;
}

template<typename CostmapT>
bool FootprintCollisionChecker<CostmapT>::worldToMap(
  double wx, double wy, unsigned int & mx, unsigned int & my)
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::pointCost(int x, int y) const
{
  return costmap_->getCost(x, y);
}

template<typename CostmapT>
void FootprintCollisionChecker<CostmapT>::setCostmap(CostmapT costmap)
{
  costmap_ = costmap;
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::footprintCostAtPose(
  double x, double y, double theta, const Footprint footprint)
{
  double cos_th = cos(theta);
  double sin_th = sin(theta);
  Footprint oriented_footprint;
  for (unsigned int i = 0; i < footprint.size(); ++i) {
    geometry_msgs::msg::Point new_pt;
    new_pt.x = x + (footprint[i].x * cos_th - footprint[i].y * sin_th);
    new_pt.y = y + (footprint[i].x * sin_th + footprint[i].y * cos_th);
    oriented_footprint.push_back(new_pt);
  }

  return footprintCost(oriented_footprint);
}

// declare our valid template parameters
template class FootprintCollisionChecker<std::shared_ptr<nav2_costmap_2d::Costmap2D>>;
template class FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>;

}  // namespace nav2_costmap_2d
