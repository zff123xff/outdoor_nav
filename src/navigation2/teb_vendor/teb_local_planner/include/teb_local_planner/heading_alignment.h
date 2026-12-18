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

struct MotionConfig
{
  double stop_speed{0.05};       // m/s
  double resume_stop_speed{0.15}; // filtered m/s, while turning
  double hard_stop_speed{0.25};  // instantaneous m/s
  double filter_tau{0.15};       // s
  double settle_time{0.15};      // retained for config compatibility; unused by debounced path
  double opposite_yaw_rate{0.05}; // rad/s
  double max_sample_gap{0.20};   // s
  int stop_confirm_count{3};     // consecutive low cycles before allowing turn
  int resume_confirm_count{3};   // consecutive high cycles before stopping turn

  bool valid() const {
    return std::isfinite(stop_speed) && std::isfinite(resume_stop_speed) &&
      std::isfinite(hard_stop_speed) && std::isfinite(filter_tau) &&
      std::isfinite(settle_time) && std::isfinite(opposite_yaw_rate) &&
      std::isfinite(max_sample_gap) && stop_speed > 0. &&
      resume_stop_speed > stop_speed && hard_stop_speed >= resume_stop_speed &&
      filter_tau > 0. && settle_time > 0. && opposite_yaw_rate > 0. &&
      max_sample_gap > 0. && stop_confirm_count >= 1 &&
      resume_confirm_count >= 1;
  }
};

class MotionGate
{
public:
  void reset() {
    turning_=false; initialized_=false; filtered_=0.;
    low_count_=0; high_count_=0;
  }
  bool turning() const {return turning_;}
  double filteredSpeed() const {return filtered_;}

  bool update(double speed, double yaw_rate, double turn, double dt, const MotionConfig &c)
  {
    if (!c.valid() || !std::isfinite(speed) || speed < 0. ||
        !std::isfinite(yaw_rate) || !std::isfinite(turn) || turn == 0. ||
        !std::isfinite(dt) || dt < 0.) {reset(); return false;}
    if (dt > c.max_sample_gap) {reset(); dt=0.;}
    if (!initialized_) {filtered_=speed; initialized_=true; dt=0.;}
    else {filtered_ += -std::expm1(-dt/c.filter_tau)*(speed-filtered_);}

    const bool opposing = yaw_rate*turn < 0. && std::abs(yaw_rate) > c.opposite_yaw_rate;
    // Hard limits stay single-cycle: they must not wait for debounce.
    if (speed >= c.hard_stop_speed || opposing) {
      turning_=false; low_count_=0; high_count_=0; return false;
    }

    // Consecutive high samples: stop turning.
    if (filtered_ > c.resume_stop_speed) {
      high_count_ += 1;
      low_count_ = 0;
      if (high_count_ >= c.resume_confirm_count) {
        high_count_ = 0;
        turning_ = false;
      }
    }
    // Consecutive low samples (raw and filtered both below stop_speed): allow turning.
    else if (speed <= c.stop_speed && filtered_ <= c.stop_speed) {
      low_count_ += 1;
      high_count_ = 0;
      if (low_count_ >= c.stop_confirm_count) {
        low_count_ = 0;
        turning_ = true;
      }
    }
    // Hysteresis band between stop_speed and resume_stop_speed:
    // neither counter advances, current state is preserved.

    return turning_;
  }
private:
  bool turning_{false}, initialized_{false};
  double filtered_{0.};
  int low_count_{0}, high_count_{0};
};

// Bound adjacent corner displacement by half a costmap cell, independent
// of the proposed angular velocity. Include both endpoint orientations.
inline double rotationSampleCount(double turn, double radius, double resolution)
{
  if (!std::isfinite(turn) || !std::isfinite(radius) || radius <= 0. ||
      !std::isfinite(resolution) || resolution <= 0.) return -1.;
  return std::max(1., std::ceil(std::abs(turn)*radius/(0.5*resolution)));
}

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
