// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#ifndef NAV2_CONTROLLER__CORRECTION_SNAPSHOT_HPP_
#define NAV2_CONTROLLER__CORRECTION_SNAPSHOT_HPP_

#include <cmath>
#include <cstdint>

namespace nav2_controller::correction_snapshot
{
// The backend's deadline is authoritative. The consumer may only tighten it.
// Use the observation time, not the TF publication or message receipt time.
inline bool fresh(
  bool valid, int64_t observation, int64_t deadline, int64_t now,
  double max_age, double max_future = 0.1)
{
  if (!valid || observation <= 0 || now <= 0 || deadline <= observation ||
    now > deadline || !std::isfinite(max_age) || max_age <= 0. ||
    !std::isfinite(max_future) || max_future < 0.) {return false;}
  const long double age = (static_cast<long double>(now) - observation) * 1e-9L;
  return age >= -max_future && age <= max_age;
}
}  // namespace nav2_controller::correction_snapshot
#endif
