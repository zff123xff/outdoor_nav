#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>

namespace fast_lio_realtime {
// Select only a completely IMU-covered scan. Bound the open-loop propagation
// since the last committed LiDAR update; never remove any IMU samples here.
// Times are real sensor nanoseconds. The caller owns all three LiDAR queues.
constexpr int64_t kBacklogTriggerNs = 200000000;
constexpr int64_t kMaximumAdvanceNs = 350000000;

template <typename Timings>
std::size_t select_scan(const Timings &timings, int64_t committed_ns,
                        int64_t imu_tail_ns) {
  if (timings.size() < 3 || committed_ns <= 0 || imu_tail_ns <= committed_ns)
    return 0;
  int64_t first_end = 0, previous_begin = 0, previous_end = 0, covered_end = 0;
  std::size_t selected = 0;
  for (std::size_t i = 0; i < timings.size(); ++i) {
    const auto &t = timings[i];
    if (t.stamp_ns <= 0 || t.point_time_max_offset_ns <= 0 ||
        t.stamp_ns > std::numeric_limits<int64_t>::max() - t.point_time_max_offset_ns)
      return 0;
    const int64_t end = t.stamp_ns + t.point_time_max_offset_ns;
    if (i == 0) {
      first_end = end;
      if (end <= committed_ns) return 0; // existing clock-reset handling
    } else if (t.stamp_ns <= previous_begin || end <= previous_end) {
      return 0; // leave abnormal sequences to existing validation
    }
    previous_begin = t.stamp_ns;
    previous_end = end;
    if (end > imu_tail_ns) break;
    covered_end = end;
    if (i > 0 && t.stamp_ns >= committed_ns &&
        end - committed_ns <= kMaximumAdvanceNs)
      selected = i;
  }
  // Require at least two scan periods of *covered* backlog, not merely a
  // new scan still waiting for its right IMU bracket.
  return covered_end >= first_end && covered_end - first_end >= kBacklogTriggerNs
      ? selected : 0;
}
}  // namespace fast_lio_realtime
