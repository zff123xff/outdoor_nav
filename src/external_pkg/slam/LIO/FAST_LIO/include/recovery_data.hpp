#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <sensor_msgs/msg/imu.hpp>

inline int64_t recovery_stamp_ns(const builtin_interfaces::msg::Time &stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

// Frame identity is the driver frame counter; timing identity is the scan begin
// stamp. Both are kept because MID360 frames may legitimately overlap in time
// while still being distinct, strictly ordered deliveries.
template<typename CloudT>
struct RecoveryScan
{
  uint64_t frame_id = 0;
  int64_t begin_ns = 0;
  int64_t end_ns = 0;
  std::shared_ptr<CloudT> cloud;
};

enum class RecoveryCollectResult
{
  kNoData,
  kWaitingForImu,
  kAccepted,
  kDroppedInvalidScan,
  kDroppedMissingCoverage,
  kDroppedStaleScan,
  kSequenceReset
};

enum class RecoveryScanPushResult
{
  kAccepted,
  kRejectedInvalid,
  kRejectedDuplicate,
  kRejectedOutOfOrder
};

// Recovery data collection owns only one decision: whether a scan is bracketed
// by a complete, uninterrupted-enough IMU window. IMU interval classification
// (normal / tolerable gap / hard discontinuity) is shared with the propagation
// path; collection never re-implements a different gap model.
template<typename CloudT>
class RecoveryDataContext
{
public:
  using ImuPtr = sensor_msgs::msg::Imu::ConstSharedPtr;
  using Scan = RecoveryScan<CloudT>;
  using Clock = std::chrono::steady_clock;

  struct ValidatedScan
  {
    Scan scan;
    std::vector<ImuPtr> imu;
    // Gaps in (normal_gap, hard_gap] crossing this scan. They stay usable and
    // must be integrated with inflated process noise, never silently accepted
    // as normal cadence.
    size_t tolerable_gap_intervals = 0;
  };

  struct GapSummary
  {
    bool hard_discontinuity = false;
    size_t tolerable_gaps = 0;
    int64_t largest_gap_ns = 0;
  };

  void configure(double hard_gap_s, size_t required_frames, double required_duration_s,
                 size_t max_imu_samples = 4096, size_t max_lidar_frames = 32,
                 double candidate_wait_timeout_s = 0.5, double normal_gap_s = 0.015)
  {
    max_imu_gap_ns = std::max<int64_t>(1, static_cast<int64_t>(hard_gap_s * 1e9));
    normal_gap_ns = std::max<int64_t>(1, static_cast<int64_t>(normal_gap_s * 1e9));
    normal_gap_ns = std::min(normal_gap_ns, max_imu_gap_ns);
    required_valid_frames = std::max<size_t>(1, required_frames);
    required_duration_ns = static_cast<int64_t>(required_duration_s * 1e9);
    imu_capacity = std::max<size_t>(2, max_imu_samples);
    lidar_capacity = std::max<size_t>(1, max_lidar_frames);
    wait_timeout = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(candidate_wait_timeout_s));
  }

  void reset()
  {
    ++sequence_generation;
    received_imu.clear();
    received_lidar.clear();
    validated_scans.clear();
    validated_imu.clear();
    last_received_imu_ns = 0;
    last_received_frame_id = 0;
    last_received_begin_ns = 0;
    last_received_scan_end_ns = 0;
    last_validated_scan_begin_ns = 0;
    last_validated_scan_end_ns = 0;
    valid_frame_count = 0;
    valid_begin_ns = 0;
    valid_end_ns = 0;
    last_counted_frame_id = 0;
    tolerable_gap_count = 0;
    recovery_data_ready = false;
    candidate_wait_started.reset();
    last_imu_receive_wall_time = Clock::time_point{};
    last_lidar_receive_wall_time = Clock::time_point{};
  }

  bool push_imu(const ImuPtr &imu)
  {
    if (!imu) return false;
    const int64_t stamp_ns = recovery_stamp_ns(imu->header.stamp);
    if (stamp_ns <= 0 || stamp_ns <= last_received_imu_ns) return false;
    if (!received_imu.empty() && stamp_ns <= recovery_stamp_ns(received_imu.back()->header.stamp))
      return false;
    // Only a hard discontinuity invalidates already validated data. A tolerable
    // gap is legitimate sensor cadence and is integrated with inflated noise.
    if (last_received_imu_ns != 0 && stamp_ns - last_received_imu_ns > max_imu_gap_ns) {
      reset_validated_sequence();
      received_lidar.clear();
      candidate_wait_started.reset();
    }
    received_imu.push_back(imu);
    last_received_imu_ns = stamp_ns;
    last_imu_receive_wall_time = Clock::now();
    while (received_imu.size() > imu_capacity) received_imu.pop_front();
    while (received_imu.size() > 2 &&
        recovery_stamp_ns(received_imu.back()->header.stamp) -
        recovery_stamp_ns(received_imu.front()->header.stamp) > max_received_duration_ns)
      received_imu.pop_front();
    return true;
  }

  // Scan identity is (frame_id, begin stamp). Overlapping time ranges from
  // consecutive frames are legal; a repeated identity or a regressing begin
  // stamp is not, and is rejected before it can reach the candidate.
  RecoveryScanPushResult push_scan(Scan scan)
  {
    if (scan.frame_id == 0 || scan.begin_ns <= 0 || scan.end_ns <= scan.begin_ns || !scan.cloud) {
      last_push_result = RecoveryScanPushResult::kRejectedInvalid;
      return last_push_result;
    }
    if (scan.frame_id == last_received_frame_id) {
      last_push_result = RecoveryScanPushResult::kRejectedDuplicate;
      return last_push_result;
    }
    if (last_received_frame_id != 0 && scan.frame_id < last_received_frame_id) {
      last_push_result = RecoveryScanPushResult::kRejectedOutOfOrder;
      return last_push_result;
    }
    if (scan.begin_ns == last_received_begin_ns) {
      last_push_result = RecoveryScanPushResult::kRejectedDuplicate;
      return last_push_result;
    }
    if (last_received_begin_ns != 0 && scan.begin_ns < last_received_begin_ns) {
      last_push_result = RecoveryScanPushResult::kRejectedOutOfOrder;
      return last_push_result;
    }
    last_received_frame_id = scan.frame_id;
    last_received_begin_ns = scan.begin_ns;
    last_received_scan_end_ns = scan.end_ns;
    last_lidar_receive_wall_time = Clock::now();
    recovery_data_ready = false;
    received_lidar.push_back(std::move(scan));
    while (received_lidar.size() > lidar_capacity) {
      received_lidar.pop_front();
      candidate_wait_started.reset();
    }
    last_push_result = RecoveryScanPushResult::kAccepted;
    return last_push_result;
  }

  RecoveryCollectResult collect_one(Clock::time_point now = Clock::now())
  {
    if (received_lidar.empty()) return RecoveryCollectResult::kNoData;
    const Scan &scan = received_lidar.front();
    if (scan.end_ns <= scan.begin_ns || !scan.cloud) {
      received_lidar.pop_front();
      candidate_wait_started.reset();
      return RecoveryCollectResult::kDroppedInvalidScan;
    }

    // Staleness is decided by scan identity (begin stamp), not by end stamp, so
    // a legal partially overlapping frame is not misread as replayed data.
    if (last_validated_scan_begin_ns != 0 && scan.begin_ns <= last_validated_scan_begin_ns) {
      received_lidar.pop_front();
      candidate_wait_started.reset();
      return RecoveryCollectResult::kDroppedStaleScan;
    }
    if (received_imu.empty()) return wait_or_drop(now);

    const int64_t oldest_ns = recovery_stamp_ns(received_imu.front()->header.stamp);
    const int64_t newest_ns = recovery_stamp_ns(received_imu.back()->header.stamp);
    if (oldest_ns > scan.begin_ns) {
      received_lidar.pop_front();
      candidate_wait_started.reset();
      return RecoveryCollectResult::kDroppedMissingCoverage;
    }
    if (newest_ns < scan.end_ns) return wait_or_drop(now);

    auto right_begin = std::lower_bound(received_imu.begin(), received_imu.end(), scan.begin_ns,
        [](const ImuPtr &imu, int64_t stamp) { return recovery_stamp_ns(imu->header.stamp) < stamp; });
    if (right_begin == received_imu.end()) return wait_or_drop(now);
    auto left = right_begin;
    if (recovery_stamp_ns((*right_begin)->header.stamp) > scan.begin_ns) {
      if (right_begin == received_imu.begin()) {
        received_lidar.pop_front();
        candidate_wait_started.reset();
        return RecoveryCollectResult::kDroppedMissingCoverage;
      }
      --left;
    }
    auto right_end = std::lower_bound(received_imu.begin(), received_imu.end(), scan.end_ns,
        [](const ImuPtr &imu, int64_t stamp) { return recovery_stamp_ns(imu->header.stamp) < stamp; });
    if (right_end == received_imu.end()) return wait_or_drop(now);

    std::vector<ImuPtr> covered(left, std::next(right_end));
    for (size_t i = 1; i < covered.size(); ++i) {
      const int64_t previous = recovery_stamp_ns(covered[i - 1]->header.stamp);
      const int64_t current = recovery_stamp_ns(covered[i]->header.stamp);
      if (current <= previous) {
        reset_validated_sequence();
        received_lidar.pop_front();
        candidate_wait_started.reset();
        return RecoveryCollectResult::kSequenceReset;
      }
    }

    std::map<int64_t, ImuPtr> merged = validated_imu;
    for (const auto &imu : covered)
      merged.emplace(recovery_stamp_ns(imu->header.stamp), imu);
    const int64_t window_begin_ns = valid_begin_ns == 0 ? scan.begin_ns : valid_begin_ns;
    GapSummary gaps = summarize_gaps(merged, window_begin_ns, scan.end_ns);
    if (gaps.hard_discontinuity) {
      // The accumulated window crosses a hard discontinuity: restart the
      // sequence from this scan alone (its own samples are still continuous).
      reset_validated_sequence();
      merged.clear();
      for (const auto &imu : covered) merged.emplace(recovery_stamp_ns(imu->header.stamp), imu);
      const GapSummary scan_gaps = summarize_gaps(merged, scan.begin_ns, scan.end_ns);
      if (scan_gaps.hard_discontinuity) {
        received_lidar.pop_front();
        candidate_wait_started.reset();
        return RecoveryCollectResult::kSequenceReset;
      }
      gaps = scan_gaps;
    } else if (last_validated_scan_end_ns != 0 && scan.begin_ns > last_validated_scan_end_ns) {
      // Connection between the previous validated window and this scan: the
      // samples in between must not hide a hard discontinuity.
      auto connection_left = merged.lower_bound(last_validated_scan_end_ns);
      auto connection_right = merged.lower_bound(scan.begin_ns);
      if (connection_left != merged.end() && connection_right != merged.end() &&
          connection_right->first - connection_left->first > max_imu_gap_ns) {
        reset_validated_sequence();
        merged.clear();
        for (const auto &imu : covered) merged.emplace(recovery_stamp_ns(imu->header.stamp), imu);
        const GapSummary scan_gaps = summarize_gaps(merged, scan.begin_ns, scan.end_ns);
        if (scan_gaps.hard_discontinuity) {
          received_lidar.pop_front();
          candidate_wait_started.reset();
          return RecoveryCollectResult::kSequenceReset;
        }
        gaps = scan_gaps;
      }
    }

    ValidatedScan accepted;
    accepted.scan = scan;
    accepted.imu = std::move(covered);
    accepted.tolerable_gap_intervals = gaps.tolerable_gaps;
    validated_scans.push_back(std::move(accepted));
    for (const auto &entry : merged) validated_imu.emplace(entry.first, entry.second);
    last_validated_scan_begin_ns = scan.begin_ns;
    last_validated_scan_end_ns = scan.end_ns;
    if (last_counted_frame_id != scan.frame_id) {
      if (valid_frame_count == 0) valid_begin_ns = scan.begin_ns;
      ++valid_frame_count;
      last_counted_frame_id = scan.frame_id;
    }
    valid_end_ns = scan.end_ns;
    received_lidar.pop_front();
    candidate_wait_started.reset();
    prune_received_imu();
    trim_validated();
    return RecoveryCollectResult::kAccepted;
  }

  bool validate() const
  {
    if (valid_frame_count < required_valid_frames || valid_begin_ns <= 0 ||
        valid_end_ns - valid_begin_ns < required_duration_ns || validated_scans.empty()) return false;
    int64_t previous = 0;
    for (const auto &entry : validated_imu) {
      if (previous != 0 && entry.first - previous > max_imu_gap_ns) return false;
      previous = entry.first;
    }
    int64_t previous_begin = 0;
    int64_t previous_end = 0;
    for (const auto &frame : validated_scans) {
      if (frame.scan.end_ns <= frame.scan.begin_ns || frame.imu.empty()) return false;
      if (previous_begin != 0 && frame.scan.begin_ns <= previous_begin) return false;
      if (previous_end != 0 && frame.scan.end_ns < previous_end) return false;
      if (recovery_stamp_ns(frame.imu.front()->header.stamp) > frame.scan.begin_ns ||
          recovery_stamp_ns(frame.imu.back()->header.stamp) < frame.scan.end_ns) return false;
      for (size_t i = 1; i < frame.imu.size(); ++i) {
        if (recovery_stamp_ns(frame.imu[i]->header.stamp) -
            recovery_stamp_ns(frame.imu[i - 1]->header.stamp) > max_imu_gap_ns) return false;
      }
      previous_begin = frame.scan.begin_ns;
      previous_end = frame.scan.end_ns;
    }
    return true;
  }

  bool ready(Clock::time_point now = Clock::now())
  {
    const bool fresh = last_imu_receive_wall_time != Clock::time_point{} &&
        last_lidar_receive_wall_time != Clock::time_point{} &&
        now - last_imu_receive_wall_time <= wait_timeout &&
        now - last_lidar_receive_wall_time <= wait_timeout;
    recovery_data_ready = fresh && received_lidar.empty() && !candidate_wait_started && validate();
    return recovery_data_ready;
  }

  size_t tolerated_gaps_in_window() const
  {
    size_t count = 0;
    for (const auto &frame : validated_scans) count += frame.tolerable_gap_intervals;
    return count;
  }

  size_t imu_capacity = 4096;
  size_t lidar_capacity = 32;
  size_t required_valid_frames = 5;
  int64_t required_duration_ns = 500000000LL;
  // Hard discontinuity bound. Collecting data never uses a stricter value than
  // the propagation path; gaps inside (normal, hard] stay usable.
  int64_t max_imu_gap_ns = 80000000LL;
  int64_t normal_gap_ns = 15000000LL;
  int64_t max_received_duration_ns = 10000000000LL;
  std::chrono::steady_clock::duration wait_timeout = std::chrono::milliseconds(500);
  std::deque<ImuPtr> received_imu;
  std::deque<Scan> received_lidar;
  std::deque<ValidatedScan> validated_scans;
  std::map<int64_t, ImuPtr> validated_imu;
  int64_t last_received_imu_ns = 0;
  uint64_t last_received_frame_id = 0;
  int64_t last_received_begin_ns = 0;
  int64_t last_received_scan_end_ns = 0;
  int64_t last_validated_scan_begin_ns = 0;
  int64_t last_validated_scan_end_ns = 0;
  size_t valid_frame_count = 0;
  int64_t valid_begin_ns = 0;
  int64_t valid_end_ns = 0;
  uint64_t last_counted_frame_id = 0;
  size_t tolerable_gap_count = 0;
  bool recovery_data_ready = false;
  uint64_t sequence_generation = 0;
  RecoveryScanPushResult last_push_result = RecoveryScanPushResult::kAccepted;
  std::optional<Clock::time_point> candidate_wait_started;
  Clock::time_point last_imu_receive_wall_time{};
  Clock::time_point last_lidar_receive_wall_time{};

private:
  RecoveryCollectResult wait_or_drop(Clock::time_point now)
  {
    recovery_data_ready = false;
    if (!candidate_wait_started) candidate_wait_started = now;
    if (now - *candidate_wait_started < wait_timeout) return RecoveryCollectResult::kWaitingForImu;
    received_lidar.pop_front();
    candidate_wait_started.reset();
    return RecoveryCollectResult::kDroppedMissingCoverage;
  }

  GapSummary summarize_gaps(const std::map<int64_t, ImuPtr> &samples, int64_t begin_ns,
                            int64_t end_ns) const
  {
    GapSummary summary;
    if (samples.empty() || end_ns <= begin_ns) return summary;
    auto it = samples.lower_bound(begin_ns);
    if (it != samples.begin()) --it;
    while (it != samples.end() && it->first < begin_ns) ++it;
    if (it == samples.end()) return summary;
    int64_t previous = it->first;
    for (++it; it != samples.end() && it->first <= end_ns; ++it) {
      const int64_t gap = it->first - previous;
      summary.largest_gap_ns = std::max(summary.largest_gap_ns, gap);
      if (gap > max_imu_gap_ns) summary.hard_discontinuity = true;
      else if (gap > normal_gap_ns) ++summary.tolerable_gaps;
      previous = it->first;
    }
    return summary;
  }

  bool has_bounded_gaps(const std::map<int64_t, ImuPtr> &samples, int64_t begin_ns,
                        int64_t end_ns) const
  {
    return !summarize_gaps(samples, begin_ns, end_ns).hard_discontinuity;
  }

  void reset_validated_sequence()
  {
    ++sequence_generation;
    validated_scans.clear();
    validated_imu.clear();
    last_validated_scan_begin_ns = 0;
    last_validated_scan_end_ns = 0;
    valid_frame_count = 0;
    valid_begin_ns = 0;
    valid_end_ns = 0;
    last_counted_frame_id = 0;
    tolerable_gap_count = 0;
    recovery_data_ready = false;
  }

  void prune_received_imu()
  {
    const int64_t history_ns = std::max<int64_t>(required_duration_ns, 500000000LL);
    int64_t retain_from_ns = std::max<int64_t>(0, last_validated_scan_end_ns - history_ns);
    if (!received_lidar.empty()) retain_from_ns = std::min(retain_from_ns, received_lidar.front().begin_ns);
    if (retain_from_ns <= 0) return;
    while (received_imu.size() > 2 &&
        recovery_stamp_ns(received_imu[1]->header.stamp) < retain_from_ns)
      received_imu.pop_front();
  }

  void trim_validated()
  {
    while (validated_scans.size() > lidar_capacity) validated_scans.pop_front();
    while (validated_imu.size() > imu_capacity && !validated_scans.empty()) {
      const int64_t cutoff_ns = validated_scans.front().scan.begin_ns;
      auto keep = validated_imu.lower_bound(cutoff_ns);
      if (keep != validated_imu.begin()) --keep;
      validated_imu.erase(validated_imu.begin(), keep);
      if (validated_imu.size() > imu_capacity) validated_scans.pop_front();
    }
    if (!validated_scans.empty()) {
      valid_begin_ns = validated_scans.front().scan.begin_ns;
      valid_end_ns = validated_scans.back().scan.end_ns;
      valid_frame_count = validated_scans.size();
      last_counted_frame_id = validated_scans.back().scan.frame_id;
      last_validated_scan_begin_ns = validated_scans.back().scan.begin_ns;
      last_validated_scan_end_ns = validated_scans.back().scan.end_ns;
      tolerable_gap_count = tolerated_gaps_in_window();
    }
  }
};
