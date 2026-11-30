// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include "nav2_regulated_pure_pursuit_controller/path_hysteresis.hpp"
#include <algorithm>
#include <cmath>
#include <utility>
#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_regulated_pure_pursuit_controller
{
namespace
{
using Pose = geometry_msgs::msg::PoseStamped;
double distance(const Pose & a, const Pose & b)
{
  return std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y);
}
double yaw(const Pose & pose)
{
  const auto & q = pose.pose.orientation;
  return std::atan2(2.0 * (q.w*q.z + q.x*q.y), q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z);
}
bool finite(const Pose & p)
{
  return std::isfinite(p.pose.position.x) && std::isfinite(p.pose.position.y);
}
// Apply the selected threshold to path cells; the footprint checker still blocks 254.
bool segmentSafe(
  const Pose & a, const Pose & b, nav2_costmap_2d::Costmap2D & map, bool block_inscribed_cost)
{
  if (!finite(a) || !finite(b)) {return false;}
  const auto blocked_cost = block_inscribed_cost ?
    nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE : nav2_costmap_2d::LETHAL_OBSTACLE;
  const int count = std::max(1, static_cast<int>(std::ceil(distance(a, b)/(map.getResolution()*.5))));
  unsigned int px = 0, py = 0;
  bool previous = false;
  for (int i = 0; i <= count; ++i) {
    const double t = static_cast<double>(i)/count;
    unsigned int x, y;
    if (!map.worldToMap(a.pose.position.x + t*(b.pose.position.x-a.pose.position.x),
      a.pose.position.y + t*(b.pose.position.y-a.pose.position.y), x, y) ||
      map.getCost(x, y) >= blocked_cost)
    {
      return false;
    }
    if (previous && x != px && y != py &&
      (map.getCost(px, y) >= blocked_cost ||
      map.getCost(x, py) >= blocked_cost))
    {
      return false;
    }
    px = x; py = y; previous = true;
  }
  return true;
}
struct Projection {
  Pose pose;
  size_t segment{0};
  double error{INFINITY}, progress{0.0}, t{0.0}, segment_yaw{0.0};
};
Projection project(const Pose & point, const nav_msgs::msg::Path & path)
{
  Projection result;
  double length = 0.0;
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i];
    const auto & b = path.poses[std::min(i+1, path.poses.size()-1)];
    const double dx = b.pose.position.x-a.pose.position.x;
    const double dy = b.pose.position.y-a.pose.position.y;
    const double squared = dx*dx+dy*dy;
    const double t = squared > 1e-12 ? std::clamp(
      ((point.pose.position.x-a.pose.position.x)*dx +
      (point.pose.position.y-a.pose.position.y)*dy)/squared, 0.0, 1.0) : 0.0;
    Pose p = a;
    p.pose.position.x += t*dx; p.pose.position.y += t*dy;
    const double error = distance(p, point);
    if (error < result.error) {
      result = {p, i, error, length + t*std::sqrt(squared), t,
        squared > 1e-12 ? std::atan2(dy, dx) : yaw(a)};
    }
    length += std::sqrt(squared);
  }
  return result;
}
bool sameGeometry(const nav_msgs::msg::Path & a, const nav_msgs::msg::Path & b)
{
  if (a.header.frame_id != b.header.frame_id || a.poses.size() != b.poses.size()) {return false;}
  for (size_t i = 0; i < a.poses.size(); ++i) {
    const auto & x = a.poses[i].pose;
    const auto & y = b.poses[i].pose;
    if (x.position.x != y.position.x || x.position.y != y.position.y ||
      x.position.z != y.position.z || x.orientation.x != y.orientation.x ||
      x.orientation.y != y.orientation.y || x.orientation.z != y.orientation.z ||
      x.orientation.w != y.orientation.w) {return false;}
  }
  return true;
}
}  // namespace

void PathHysteresis::reset()
{
  selected_.poses.clear(); current_id_ = 0; last_switch_ = 0.0;
  geometry_revision_ = 0; lineage_id_ = 0; base_s_ = 0.0; lineage_valid_ = false;
}

void PathHysteresis::setGoal(const nav_msgs::msg::Path & guide)
{
  if (guide.poses.empty()) {reset(); have_goal_ = false; return;}
  const auto & end = guide.poses.back();
  const double angle = yaw(end)-yaw(goal_);
  if (!have_goal_ || frame_ != guide.header.frame_id || distance(goal_, end) > 1e-3 ||
    std::abs(goal_.pose.position.z-end.pose.position.z) > 1e-3 ||
    std::abs(std::atan2(std::sin(angle), std::cos(angle))) > 1e-3)
  {
    reset();
  }
  have_goal_ = true; goal_ = end; frame_ = guide.header.frame_id;
}

nav_msgs::msg::Path PathHysteresis::remaining(
  const nav_msgs::msg::Path & path, const Pose & robot, const Pose & goal,
  nav2_costmap_2d::Costmap2D & map, nav_msgs::msg::Path * guide,
  ProjectionTrace * trace) const
{
  nav_msgs::msg::Path result;
  if (guide) {guide->poses.clear();}
  if (path.poses.empty() || !finite(robot) || !finite(goal)) {return result;}
  const auto start = project(robot, path);
  const auto finish = project(goal, path);
  if (trace) {
    trace->robot_x = robot.pose.position.x;
    trace->robot_y = robot.pose.position.y;
    trace->robot_stamp_sec = robot.header.stamp.sec;
    trace->robot_stamp_nanosec = robot.header.stamp.nanosec;
    trace->robot_frame = robot.header.frame_id;
    trace->valid = std::isfinite(start.error);
    trace->segment_idx = start.segment;
    trace->project_t = start.t;
    trace->project_error = start.error;
    trace->local_s = start.progress;
    trace->projected_x = start.pose.pose.position.x;
    trace->projected_y = start.pose.pose.position.y;
    trace->segment_yaw = start.segment_yaw;
    trace->robot_yaw = yaw(robot);
    if (start.error > 1e-9) {
      trace->connection_length = start.error;
      const double connection_yaw = std::atan2(
        start.pose.pose.position.y - robot.pose.position.y,
        start.pose.pose.position.x - robot.pose.position.x);
      trace->connection_yaw = connection_yaw;
      const double delta = connection_yaw - trace->robot_yaw;
      trace->connection_yaw_error = std::atan2(std::sin(delta), std::cos(delta));
    }
    trace->output_lineage_valid = trace->lineage_valid && start.error <= 1e-3;
  }
  // A robot far away from the retained route must not be pulled back onto it.
  // In sticky mode a collision-free connector can rejoin the same route.
  if (!switch_only_on_obstacle && start.error > std::max(.5, 3.0*map.getResolution())) {
    return result;
  }
  // At the beginning of a retained guide, an off-path robot can be ahead of
  // its old start while both the guide tangent and the connector point back.
  // This is the R96 -> R95 case: the previous robot pose is not a rejoin goal.
  if (start.segment == 0 && start.t <= 1e-9 && start.error > map.getResolution() * .5 &&
    path.poses.size() > 1)
  {
    const double guide_dx = path.poses[1].pose.position.x - path.poses[0].pose.position.x;
    const double guide_dy = path.poses[1].pose.position.y - path.poses[0].pose.position.y;
    const double robot_dx = robot.pose.position.x - path.poses[0].pose.position.x;
    const double robot_dy = robot.pose.position.y - path.poses[0].pose.position.y;
    const double connection_error = trace ? trace->connection_yaw_error : std::atan2(
      std::sin(std::atan2(-robot_dy, -robot_dx) - yaw(robot)),
      std::cos(std::atan2(-robot_dy, -robot_dx) - yaw(robot)));
    if (guide_dx * robot_dx + guide_dy * robot_dy < 0.0 &&
      std::cos(connection_error) < 0.0)
    {
      if (trace) {trace->connection_valid = false;}
      return result;
    }
  }
  // A shrinking rolling horizon must crop the old route, never double back from its tail.
  const bool crop = finish.error < (switch_only_on_obstacle ?
    std::max(.3, 3.0*map.getResolution()) : 1e-6);
  if (crop && finish.progress + 1e-6 < start.progress) {return result;}
  // Keep only geometry from the retained guide. The robot-to-projection
  // connector and the rolling candidate goal belong to this control cycle.
  if (guide) {
    guide->header = path.header;
    guide->poses.push_back(start.pose);
    for (size_t i = start.segment + 1; i < path.poses.size(); ++i) {
      guide->poses.push_back(path.poses[i]);
    }
  }
  result.header = path.header;
  result.poses.push_back(robot);
  if (start.error > 1e-9) {result.poses.push_back(start.pose);}
  const size_t end = crop ? std::min(finish.segment+1, path.poses.size()) : path.poses.size();
  for (size_t i = start.segment+1; i < end; ++i) {result.poses.push_back(path.poses[i]);}
  // A rolling local goal can advance. Connect to the exact same endpoint before scoring.
  // The connector is subject to all validation below; no unchecked shortcut is retained.
  if (!switch_only_on_obstacle || crop) {
    if (distance(result.poses.back(), goal) > 1e-9) {
      result.poses.push_back(goal);
      if (trace && finish.error > 1e-9) {trace->output_lineage_valid = false;}
    }
    else {result.poses.back() = goal;}
  }
  if (!switch_only_on_obstacle) {return result;}

  // The rolling costmap can move past the old local horizon. Keep the safe
  // prefix of the same route instead of treating its out-of-map tail as a
  // reason to replace the entire path.
  nav_msgs::msg::Path clipped;
  clipped.header = result.header;
  unsigned int mx, my;
  if (!map.worldToMap(result.poses.front().pose.position.x,
    result.poses.front().pose.position.y, mx, my)) {return clipped;}
  clipped.poses.push_back(result.poses.front());
  for (size_t i = 1; i < result.poses.size(); ++i) {
    const auto & a = result.poses[i-1];
    const auto & b = result.poses[i];
    Pose last_inside = a;
    const int count = std::max(1, static_cast<int>(std::ceil(
      distance(a, b) / (map.getResolution() * .5))));
    for (int j = 1; j <= count; ++j) {
      const double t = static_cast<double>(j) / count;
      Pose sample = a;
      sample.pose.position.x += t * (b.pose.position.x - a.pose.position.x);
      sample.pose.position.y += t * (b.pose.position.y - a.pose.position.y);
      if (!map.worldToMap(sample.pose.position.x, sample.pose.position.y, mx, my)) {
        if (distance(clipped.poses.back(), last_inside) > 1e-9) {
          clipped.poses.push_back(last_inside);
        }
        return clipped;
      }
      last_inside = sample;
    }
    clipped.poses.push_back(b);
  }
  return clipped;
}

double PathHysteresis::score(
  const nav_msgs::msg::Path & path, nav2_costmap_2d::Costmap2D & map,
  double euclidean_weight, double traversal_weight, const SafetyCheck & safety) const
{
  if (path.poses.empty()) {return INFINITY;}
  double total = 0.0;
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i];
    const auto & b = path.poses[std::min(i+1, path.poses.size()-1)];
    if (!segmentSafe(a, b, map, block_inscribed_cost)) {return INFINITY;}
    const double length = distance(a, b);
    const int count = std::max(1, static_cast<int>(std::ceil(length/(map.getResolution()*.5))));
    const double heading = length > 1e-9 ?
      std::atan2(b.pose.position.y-a.pose.position.y, b.pose.position.x-a.pose.position.x) : yaw(a);
    double previous_density = 0.0;
    for (int j = 0; j <= count; ++j) {
      const double t = static_cast<double>(j)/count;
      const double wx = a.pose.position.x + t*(b.pose.position.x-a.pose.position.x);
      const double wy = a.pose.position.y + t*(b.pose.position.y-a.pose.position.y);
      unsigned int x, y;
      if (!map.worldToMap(wx, wy, x, y) || (safety && !safety(wx, wy, heading))) {return INFINITY;}
      // Theta*'s exact cost transform/weights, integrated over metres, not waypoint count.
      const double normalized = (26.0 + .9*map.getCost(x, y))/252.0;
      const double density = euclidean_weight + traversal_weight*normalized*normalized;
      if (j > 0) {total += .5*(previous_density+density)*length/count;}
      previous_density = density;
    }
  }
  return total;
}

bool PathHysteresis::sameRoute(
  const nav_msgs::msg::Path & a, const nav_msgs::msg::Path & b,
  nav2_costmap_2d::Costmap2D & map) const
{
  if (a.poses.empty() || b.poses.empty()) {return false;}
  const double tolerance = std::max(.3, 3.0*map.getResolution());
  auto matches = [&](const nav_msgs::msg::Path & from, const nav_msgs::msg::Path & to) {
      double last_progress = 0.0;
      for (size_t i = 0; i < from.poses.size(); ++i) {
        const auto & begin = from.poses[i];
        const auto & end = from.poses[std::min(i+1, from.poses.size()-1)];
        const int count = std::max(1, static_cast<int>(std::ceil(
          distance(begin, end)/std::max(.1, map.getResolution()))));
        for (int j = 0; j <= count; ++j) {
          Pose p = begin;
          const double t = static_cast<double>(j)/count;
          p.pose.position.x += t*(end.pose.position.x-begin.pose.position.x);
          p.pose.position.y += t*(end.pose.position.y-begin.pose.position.y);
          const auto match = project(p, to);
          if (match.error > tolerance || match.progress + tolerance < last_progress ||
            !segmentSafe(p, match.pose, map, block_inscribed_cost)) {return false;}
          last_progress = std::max(last_progress, match.progress);
        }
      }
      return true;
    };
  return matches(a, b) && matches(b, a);
}

nav_msgs::msg::Path PathHysteresis::select(
  const nav_msgs::msg::Path & candidate, const Pose & robot,
  nav2_costmap_2d::Costmap2D & map, double now,
  double euclidean_weight, double traversal_weight, const SafetyCheck & retained_safety,
  uint64_t cycle_seq)
{
  decision_ = Decision{};
  auto & trace = decision_.projection;
  trace.cycle_seq = cycle_seq;
  trace.path_id = current_id_;
  trace.lineage_id = lineage_id_;
  trace.input_geometry_rev = geometry_revision_;
  trace.input_points = selected_.poses.size();
  if (!selected_.poses.empty()) {
    trace.input_first_x = selected_.poses[0].pose.position.x;
    trace.input_first_y = selected_.poses[0].pose.position.y;
  }
  if (selected_.poses.size() > 1) {
    trace.input_second_x = selected_.poses[1].pose.position.x;
    trace.input_second_y = selected_.poses[1].pose.position.y;
  }
  trace.base_s = lineage_valid_ ? base_s_ : std::numeric_limits<double>::quiet_NaN();
  trace.lineage_valid = lineage_valid_;
  if (!enabled || candidate.poses.empty()) {
    reset(); decision_.reason = enabled ? "planner_failed" : "disabled";
    trace.selected_source = "candidate";
    return candidate;  // In particular, planner failure never resurrects a cached path.
  }
  decision_.current_id = current_id_;
  nav_msgs::msg::Path advanced_guide;
  auto previous = remaining(selected_, robot, candidate.poses.back(), map, &advanced_guide, &trace);
  trace.output_points = previous.poses.size();
  trace.guide_output_points = advanced_guide.poses.size();
  if (!previous.poses.empty()) {
    trace.output_first_x = previous.poses[0].pose.position.x;
    trace.output_first_y = previous.poses[0].pose.position.y;
  }
  if (previous.poses.size() > 1) {
    trace.output_second_x = previous.poses[1].pose.position.x;
    trace.output_second_y = previous.poses[1].pose.position.y;
  }
  if (previous.poses.size() > 2) {
    trace.output_third_x = previous.poses[2].pose.position.x;
    trace.output_third_y = previous.poses[2].pose.position.y;
  }
  decision_.current_cost = score(previous, map, euclidean_weight, traversal_weight, retained_safety);
  const bool horizon_complete = switch_only_on_obstacle && current_id_ &&
    !selected_.poses.empty() && distance(robot, selected_.poses.back()) < .5;
  // The candidate needs a footprint scan only when it can actually be used.
  decision_.candidate_cost = score(candidate, map, euclidean_weight, traversal_weight,
    switch_only_on_obstacle && (!std::isfinite(decision_.current_cost) || horizon_complete) ?
    retained_safety : SafetyCheck{});
  decision_.current_valid = std::isfinite(decision_.current_cost);
  decision_.candidate_valid = std::isfinite(decision_.candidate_cost);
  const bool same = !switch_only_on_obstacle && decision_.current_valid &&
    decision_.candidate_valid && sameRoute(previous, candidate, map);
  decision_.candidate_id = same ? current_id_ : next_id_;
  bool take_candidate = true;
  if (!decision_.current_valid) {
    decision_.reason = current_id_ ?
      (horizon_complete ? "horizon_continue" :
      (!trace.connection_valid ? "current_untrackable" :
      (switch_only_on_obstacle ? "current_blocked" : "current_invalid"))) : "initial";
  } else if (!decision_.candidate_valid) {
    decision_.reason = "candidate_invalid"; take_candidate = false;
  } else if (horizon_complete) {
    decision_.reason = "horizon_continue";
  } else if (same) {
    decision_.reason = "same_route";
    if (switch_only_on_obstacle) {take_candidate = false;}
  } else if (switch_only_on_obstacle) {
    decision_.reason = "route_locked"; take_candidate = false;
  } else if (now-last_switch_ < min_switch_interval) {
    decision_.reason = "min_switch_interval"; take_candidate = false;
  } else if (!(decision_.candidate_cost+switch_penalty < decision_.current_cost)) {
    decision_.reason = "switch_penalty"; take_candidate = false;
  } else {
    decision_.reason = "cost_improved";
  }
  decision_.switched = take_candidate && current_id_ != 0 && !same && !horizon_complete;
  if (take_candidate) {
    if (!decision_.candidate_valid) {
      reset();
      trace.selected_source = "none";
      return switch_only_on_obstacle ? nav_msgs::msg::Path{} : candidate;
    }
    if (!same && !horizon_complete) {current_id_ = next_id_++; last_switch_ = now;}
    const bool changed = !sameGeometry(selected_, candidate);
    selected_ = candidate;
    trace.selected_source = "candidate";
    lineage_id_ = next_lineage_id_++;
    base_s_ = 0.0;
    lineage_valid_ = true;
    if (changed) {geometry_revision_ = next_geometry_revision_++;}
  } else {
    const bool changed = !sameGeometry(selected_, advanced_guide);
    if (!advanced_guide.poses.empty()) {
      base_s_ += trace.local_s;
    } else {
      lineage_valid_ = false;
    }
    selected_ = std::move(advanced_guide);
    trace.selected_source = "retained";
    if (changed) {geometry_revision_ = next_geometry_revision_++;}
  }
  trace.output_geometry_rev = geometry_revision_;
  trace.final_selected_points = take_candidate ? selected_.poses.size() : previous.poses.size();
  return take_candidate ? selected_ : previous;
}
}  // namespace nav2_regulated_pure_pursuit_controller
