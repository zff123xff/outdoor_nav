// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace teb_local_planner
{
namespace heading_alignment
{
constexpr double pi = 3.14159265358979323846;
inline double wrap(double a) {return std::remainder(a, 2. * pi);}

// Sample along the retained forward guide, not the distant mission endpoint.
// get(i) returns a planar point with x and y fields.
template<class GetPoint>
bool pathHeading(std::size_t count, GetPoint get, double rx, double ry,
  double lookahead, double & heading)
{
  if (count == 0 || !(lookahead > 0.)) {return false;}
  auto p = get(0);
  double length = 0.;
  for (std::size_t i = 1; i < count; ++i) {
    const auto next = get(i);
    const double ds = std::hypot(next.x - p.x, next.y - p.y);
    if (ds > 1e-9 && length + ds >= lookahead) {
      const double f = (lookahead - length) / ds;
      p.x += f * (next.x - p.x); p.y += f * (next.y - p.y);
      break;
    }
    length += ds;
    p = next;
  }
  const double dx = p.x - rx, dy = p.y - ry;
  if (!std::isfinite(dx) || !std::isfinite(dy) || std::hypot(dx, dy) < 0.05) {
    return false;
  }
  heading = std::atan2(dy, dx);
  return true;
}

class State
{
public:
  bool active() const {return direction_ != 0;}
  void reset() {direction_ = 0;}

  // Signed remaining turn. Zero means normal tracking. Latch the direction
  // across the +/-pi branch cut, but allow a materially changed guide or a
  // large overshoot to select a new shortest direction.
  double update(double heading, double yaw, double enter, double exit)
  {
    const double error = wrap(heading - yaw);
    if (!std::isfinite(error)) {reset(); return 0.;}
    if (active() && std::abs(wrap(heading - target_)) > pi / 4.) {reset();}
    if (active() && std::abs(error) <= exit) {reset(); return 0.;}
    if (!active()) {
      if (std::abs(error) <= enter) {return 0.;}
      direction_ = error >= 0. ? 1 : -1;
      target_ = heading;
    }
    double remaining = direction_ * error;
    if (remaining < 0.) {remaining += 2. * pi;}
    if (remaining > pi + pi / 4.) {
      direction_ = error >= 0. ? 1 : -1;
      remaining = std::abs(error);
      target_ = heading;
    }
    return direction_ * remaining;
  }
private:
  int direction_{0};
  double target_{0.};
};

// Proportional rate, angular limit, braking envelope and a per-cycle ramp.
// The previous value is the last proposed alignment command, not an actuator
// feedback guarantee. The caller must independently check every command.
inline double angularCommand(double turn, double previous, double max_w,
  double acc, double dt)
{
  if (!std::isfinite(turn) || !std::isfinite(previous) ||
    !std::isfinite(max_w) || !std::isfinite(acc) || !std::isfinite(dt) ||
    !(max_w > 0.) || !(acc > 0.) || !(dt > 0.) || turn == 0.) {return 0.;}
  const double direction = turn > 0. ? 1. : -1.;
  const double target = std::min({max_w, std::abs(turn), std::sqrt(2. * acc * std::abs(turn))});
  const double ramp = std::max(0., direction * previous) + acc * dt;
  return direction * std::min(target, ramp);
}
}  // namespace heading_alignment
}  // namespace teb_local_planner
