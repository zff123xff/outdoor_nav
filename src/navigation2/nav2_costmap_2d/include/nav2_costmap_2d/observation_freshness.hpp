// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <atomic>
#include <cstdint>

namespace nav2_costmap_2d
{
// Acquisition-time validity of the last committed observation. A zero age
// limit preserves legacy layers' current flag semantics.
class ObservationFreshness
{
public:
  void configure(int64_t max_age_ns) noexcept
  {
    stamp_ns_.store(0);
    max_age_ns_.store(max_age_ns);
  }
  void commit(int64_t stamp_ns) noexcept {stamp_ns_.store(stamp_ns);}
  void invalidate() noexcept {stamp_ns_.store(0);}
  bool enabled() const noexcept {return max_age_ns_.load() > 0;}
  bool validAt(int64_t now_ns) const noexcept
  {
    const int64_t max_age = max_age_ns_.load();
    if (max_age <= 0) {return true;}
    const int64_t stamp = stamp_ns_.load();
    return stamp > 0 && now_ns >= stamp && now_ns - stamp <= max_age;
  }
private:
  std::atomic<int64_t> stamp_ns_{0};
  std::atomic<int64_t> max_age_ns_{0};
};
}  // namespace nav2_costmap_2d
