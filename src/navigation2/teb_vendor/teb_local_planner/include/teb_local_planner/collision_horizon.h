#pragma once

#include <algorithm>
#include <cmath>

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

  void reset() noexcept {extra_ = 0.;}

private:
  double extra_{0.};
};

inline double commandSweepHorizon(double controller_frequency) noexcept
{
  if (!std::isfinite(controller_frequency) || !(controller_frequency > 0.)) return 0.;
  const double period = 1. / controller_frequency;
  return std::isfinite(period) && period > 0. ? period : 0.;
}
}  // namespace teb_local_planner
