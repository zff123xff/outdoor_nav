#pragma once
#include <cstdint>

namespace lio_timing {
// Times are ROS sensor time (ns), except commit receipt is recorded separately.
// Access is serialized by the backend request/state locks.
struct CorrectionTiming {
  int64_t observation_ns{0}, commit_ros_ns{0}, published_ns{0};
  bool can_commit(int64_t observation) const {
    return observation > 0 && observation > observation_ns;
  }
  void commit(int64_t observation, int64_t now) {
    observation_ns = observation;
    commit_ros_ns = now;
  }
  void invalidate() { observation_ns = 0; commit_ros_ns = 0; }
  bool can_publish(int64_t odom, int64_t now, double max_odom_age,
                   double max_correction_age, double max_future) const {
    if (observation_ns <= 0 || commit_ros_ns <= 0 || now <= 0 ||
        odom <= published_ns || odom < observation_ns) return false;
    const long double odom_age = (static_cast<long double>(now) - odom) * 1e-9L;
    const long double correction_age = (static_cast<long double>(now) - observation_ns) * 1e-9L;
    return odom_age >= -max_future && odom_age <= max_odom_age &&
           correction_age >= -max_future && correction_age <= max_correction_age &&
           now >= commit_ros_ns;
  }
};
}  // namespace lio_timing
