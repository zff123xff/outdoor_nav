#include "lidar_backlog.hpp"
#include <cassert>
#include <deque>
#include <limits>

struct Timing { int64_t stamp_ns; int64_t point_time_max_offset_ns; };
int main() {
  constexpr int64_t ms = 1000000;
  constexpr int64_t t = 1000 * ms;
  std::deque<Timing> scans;
  for (int i = 0; i < 13; ++i) scans.push_back({t + i * 100 * ms, 100 * ms});
  using fast_lio_realtime::select_scan;
  assert(select_scan(scans, t, t + 1300 * ms) == 2);
  assert(select_scan(scans, t, t + 299 * ms) == 0);
  assert(select_scan(scans, t, t + 300 * ms) == 2);
  assert(select_scan(scans, 0, t + 1300 * ms) == 0);
  assert(select_scan(scans, t - 400 * ms, t + 1300 * ms) == 0);
  assert(select_scan(scans, t + 100 * ms, t + 1300 * ms) == 0);
  auto bad = scans; bad[1].stamp_ns = bad[0].stamp_ns;
  assert(select_scan(bad, t, t + 1300 * ms) == 0);
  bad = scans; bad[1].point_time_max_offset_ns = 0;
  assert(select_scan(bad, t, t + 1300 * ms) == 0);
  bad = scans; bad[1].stamp_ns = std::numeric_limits<int64_t>::max();
  assert(select_scan(bad, t, t + 1300 * ms) == 0);
  // Catch-up advances at most 350 ms per accepted posterior.
  int64_t committed = t;
  while (scans.size() > 2) {
    const auto skip = select_scan(scans, committed, t + 1300 * ms);
    for (std::size_t i = 0; i < skip; ++i) scans.pop_front();
    const auto end = scans.front().stamp_ns + scans.front().point_time_max_offset_ns;
    assert(end > committed && end - committed <= 350 * ms);
    committed = end; scans.pop_front();
  }
  assert(committed >= t + 1100 * ms);
}
