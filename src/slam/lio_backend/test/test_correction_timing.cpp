#include "correction_timing.hpp"
#include <iostream>
#define CHECK(expr) do { if (!(expr)) { std::cerr << #expr << '\n'; return 1; } } while (false)
int main() {
  using lio_timing::CorrectionTiming;
  CorrectionTiming t;
  constexpr int64_t s = 1000000000LL;
  auto ready = [&](int64_t odom, int64_t now) { return t.can_publish(odom, now, .3, 2., .1); };
  CHECK(!ready(s, s));
  CHECK(t.can_commit(s)); t.commit(s, s + 400000000);
  CHECK(ready(s + 300000000, s + 440000000));
  t.published_ns = s + 300000000;
  CHECK(!ready(t.published_ns, s + 450000000));
  CHECK(t.can_commit(s + 100000000)); // delayed match older than published TF is valid
  t.commit(s + 100000000, s + 600000000);
  CHECK(!t.can_commit(s));
  CHECK(ready(s + 500000000, s + 650000000));
  CHECK(!ready(s + 400000000, s + 800000000)); // stale odom
  CHECK(!ready(4*s, 4*s)); // optional finite correction limit still works
  auto unlimited = [&](int64_t odom, int64_t now) { return t.can_publish(odom, now, .3, 0., .1); };
  CHECK(unlimited(4*s, 4*s));
  CHECK(unlimited(3600*s, 3600*s));
  CHECK(t.degraded(4*s, 2.));
  CHECK(!t.degraded(2*s, 2.));
  CHECK(!unlimited(3600*s, 3601*s)); // stale odom still rejected
  CHECK(!unlimited(3601*s, 3600*s)); // future odom still rejected
  CHECK(!unlimited(t.published_ns, 3600*s)); // duplicate odom never refreshed
  CHECK(!unlimited(s, s)); // clock rollback / odom predates correction
  CHECK(!ready(2*s, s + 700000000)); // future odom
  t.invalidate(); CHECK(!ready(2*s, 2*s)); CHECK(!unlimited(3600*s, 3600*s));
  t.commit(2*s, 2*s + 100000000); CHECK(!ready(s + 900000000, 2*s));
  CHECK(ready(2*s, 2*s + 100000000));
  CHECK(!t.degraded(2*s + 100000000, 2.));
  std::cout << "correction timing tests passed\n";
}
