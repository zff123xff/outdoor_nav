// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <mutex>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include "teb_local_planner/lethal_geometry.h"

namespace teb_local_planner
{
// No dependency on DWB or inflation: test the entire padded polygon against
// every overlapping lethal square. Unknown (255) is traversable by policy,
// but outside the allocated map or malformed geometry is never traversable.
class LethalFootprintChecker
{
public:
  explicit LethalFootprintChecker(nav2_costmap_2d::Costmap2D * map) : map_(map) {}
  double resolution() const {return map_->getResolution();}

  bool isFree(const geometry_msgs::msg::Pose2D & pose,
    const std::vector<geometry_msgs::msg::Point> & footprint) const
  {
    if (!map_ || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.theta)) {return false;}
    std::vector<lethal_geometry::Point> polygon;
    polygon.reserve(footprint.size());
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    double xmin = std::numeric_limits<double>::infinity(), ymin = xmin;
    double xmax = -xmin, ymax = -xmin;
    for (const auto & p : footprint) {
      const double x = pose.x + c * p.x - s * p.y;
      const double y = pose.y + s * p.x + c * p.y;
      polygon.push_back({x, y});
      xmin = std::min(xmin, x); ymin = std::min(ymin, y);
      xmax = std::max(xmax, x); ymax = std::max(ymax, y);
    }
    if (!lethal_geometry::convex(polygon)) {return false;}
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map_->getMutex());
    unsigned int minx, miny, maxx, maxy;
    if (!map_->worldToMap(xmin, ymin, minx, miny) ||
      !map_->worldToMap(xmax, ymax, maxx, maxy)) {return false;}
    // Include a neighbouring cell at exact grid-boundary contact.
    if (minx > 0) {--minx;}
    if (miny > 0) {--miny;}
    const double half = map_->getResolution() * 0.5;
    for (unsigned int y = miny; y <= maxy; ++y) {
      for (unsigned int x = minx; x <= maxx; ++x) {
        if (!lethal_geometry::lethal(map_->getCost(x, y))) {continue;}
        double wx, wy;
        map_->mapToWorld(x, y, wx, wy);
        if (lethal_geometry::intersectsCell(polygon, wx, wy, half)) {return false;}
      }
    }
    return true;
  }

private:
  nav2_costmap_2d::Costmap2D * map_;
};
}  // namespace teb_local_planner
