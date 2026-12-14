#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <utility>
#include <cstddef>

namespace nav2_net_system
{
struct RoutePoint {double x; double y;};

/// Immutable route geometry; progress is independent of the waypoint container.
class RouteProgress
{
public:
  void reset(std::vector<RoutePoint> points)
  {
    points_ = std::move(points);
    cumulative_.assign(points_.size(), 0.0);
    for (size_t i = 1; i < points_.size(); ++i) {
      cumulative_[i] = cumulative_[i - 1] +
        std::hypot(points_[i].x - points_[i - 1].x, points_[i].y - points_[i - 1].y);
    }
    progress_ = 0.0;
    confirmed_ = 0.0;
    have_anchor_ = false;
  }

  double progress() const {return progress_;}
  double confirmed() const {return confirmed_;}
  double total() const {return cumulative_.empty() ? 0.0 : cumulative_.back();}
  const std::vector<double> & cumulative() const {return cumulative_;}

  void observe(double x, double y)
  {
    if (!std::isfinite(x) || !std::isfinite(y) || points_.size() < 2) {return;}
    if (!have_anchor_) {anchor_ = {x, y}; have_anchor_ = true; return;}
    const double motion = std::hypot(x - anchor_.x, y - anchor_.y);
    // A stationary pose must never consume a waypoint at each timer tick.
    if (motion < 0.03) {return;}
    anchor_ = {x, y};
    // Limit forward projection at crossings and after localization corrections.
    const double limit = std::min(total(), progress_ + std::min(2.0 * motion, 2.0));
    double best_distance = std::numeric_limits<double>::infinity();
    double best_arc = progress_;
    for (size_t i = 0; i + 1 < points_.size(); ++i) {
      const double length = cumulative_[i + 1] - cumulative_[i];
      if (length <= 1e-9 || cumulative_[i + 1] < progress_) {continue;}
      if (cumulative_[i] > limit) {break;}
      const double lo = std::max(0.0, (progress_ - cumulative_[i]) / length);
      const double hi = std::min(1.0, (limit - cumulative_[i]) / length);
      if (lo > hi) {continue;}
      const double dx = points_[i + 1].x - points_[i].x;
      const double dy = points_[i + 1].y - points_[i].y;
      const double t = std::clamp(
        ((x - points_[i].x) * dx + (y - points_[i].y) * dy) /
        (length * length), lo, hi);
      const double d = std::hypot(x - points_[i].x - t * dx, y - points_[i].y - t * dy);
      if (d < best_distance) {
        best_distance = d;
        best_arc = cumulative_[i] + t * length;
      }
    }
    // An off-route bypass must not snap the progress onto a remote segment.
    if (best_distance <= 1.0) {progress_ = std::max(progress_, best_arc);}
  }

  // Only a successful FollowPath action may confirm a slice endpoint.
  void confirm(double arc)
  {
    confirmed_ = std::clamp(std::max(confirmed_, arc), 0.0, total());
    progress_ = confirmed_;
    have_anchor_ = false;
  }

private:
  std::vector<RoutePoint> points_;
  std::vector<double> cumulative_;
  double progress_{0.0};
  double confirmed_{0.0};
  RoutePoint anchor_{0.0, 0.0};
  bool have_anchor_{false};
};
}  // namespace nav2_net_system
