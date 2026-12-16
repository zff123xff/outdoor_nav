// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include "teb_local_planner/obstacles.h"
#include "teb_local_planner/lethal_geometry.h"

namespace teb_local_planner
{
// Keep point-centroid APIs for association/visualization. The deployed convex
// polygon footprint uses the actual square, including signed penetration.
class GridCellObstacle : public PointObstacle
{
public:
  GridCellObstacle(const Eigen::Vector2d & center, double half, bool collision_feedback=false)
  : PointObstacle(center), half_(half), collision_feedback_(collision_feedback) {}
  double halfExtent() const noexcept {return half_;}
  bool wasCollisionFeedback() const noexcept {return collision_feedback_;}
  using PointObstacle::getMinimumDistance;
  double getMinimumDistance(const Point2dContainer & polygon) const override
  {
    if (polygon.size() < 3) {
      return PointObstacle::getMinimumDistance(polygon) - std::sqrt(2.) * half_;
    }
    return lethal_geometry::signedCellDistance(polygon.size(),
      [&](size_t i) {return lethal_geometry::Point{polygon[i].x(), polygon[i].y()};},
      x(), y(), half_);
  }
private:
  double half_;
  bool collision_feedback_;
};
}  // namespace teb_local_planner
