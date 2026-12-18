#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace teb_local_planner
{
// Lengths are cumulative distances along the guide, not heading offsets.
class CollisionHorizon
{
public:
  static constexpr double step = 0.5;
  static constexpr double max_extra = 3.0;

  double effective(double base) const noexcept
  {
    return std::isfinite(base) && base > 0. ? base + extra_ : base;
  }

  bool extended(double base) const noexcept
  {
    return std::isfinite(base) && base > 0. && extra_ > 0.;
  }

  bool extend(double base, double next_guide_distance, bool start_free, bool lethal_hit) noexcept
  {
    if (!std::isfinite(base) || !(base > 0.) || !start_free || !lethal_hit ||
        !std::isfinite(next_guide_distance) ||
        !(next_guide_distance > effective(base)) ||
        next_guide_distance > base + max_extra || extra_ >= max_extra) {
      return false;
    }
    // Include at least the next actual source vertex, even on a sparse guide.
    extra_ = std::min(max_extra, std::max(extra_ + step, next_guide_distance - base));
    return true;
  }

  // Search only the already clipped guide. Index 0 is the robot anchor.
  // A blocked mission goal must never be silently replaced by a nearer goal.
  template<class Free>
  std::size_t selectEndpoint(const std::vector<double> & arc, std::size_t nominal,
                             double base, bool mission_goal, Free free)
  {
    if (free(nominal)) return nominal;
    successes_ = 0;
    if (mission_goal || nominal == 0 || !(base > 0.)) return nominal;

    // Bound time spent holding the master grid lock, including on dense paths.
    constexpr std::size_t budget = 64;
    for (std::size_t i = nominal + 1; i < arc.size() && i - nominal <= budget; ++i) {
      if (arc[i] > base + max_extra) break;
      if (free(i)) {
        extra_ = std::min(max_extra, std::max(extra_, arc[i] - base));
        return i;
      }
    }
    for (std::size_t i = nominal - 1; i > 0 && nominal - i <= budget; --i) {
      if (arc[i] < std::min(base, 0.5)) break;
      if (free(i)) {
        extra_ = std::max(0., arc[i] - base);
        return i;
      }
    }
    return nominal;
  }

  bool retryCollision(bool valid_band) noexcept
  {
    successes_ = 0;
    retry_ = valid_band && !retry_;
    return retry_;
  }

  void accepted() noexcept
  {
    retry_ = false;
    if (extra_ > 0. && ++successes_ >= 5) {
      extra_ = std::max(0., extra_ - step);
      successes_ = 0;
    }
  }

  void reset() noexcept {extra_ = 0.; successes_ = 0; retry_ = false;}

private:
  double extra_{0.};
  unsigned int successes_{0};
  bool retry_{false};
};

inline double commandSweepHorizon(double controller_frequency) noexcept
{
  if (!std::isfinite(controller_frequency) || !(controller_frequency > 0.)) return 0.;
  const double period = 1. / controller_frequency;
  return std::isfinite(period) && period > 0. ? period : 0.;
}
}  // namespace teb_local_planner
