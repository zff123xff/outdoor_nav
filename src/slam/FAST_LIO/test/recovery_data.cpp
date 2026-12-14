#include "recovery_data.hpp"

#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
void check_impl(bool ok, int line)
{
  if (!ok) throw std::runtime_error("recovery data test failed at line " + std::to_string(line));
}
#define CHECK(expr) check_impl((expr), __LINE__)

constexpr int64_t kEpochNs = 1700000000000000000LL;

sensor_msgs::msg::Imu::ConstSharedPtr imu_at(int64_t offset_ns)
{
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  const int64_t ns = kEpochNs + offset_ns;
  msg->header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  msg->header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  msg->linear_acceleration.z = 1.0;
  return msg;
}

RecoveryScan<int> scan_at(uint64_t id, int64_t begin_ns, int64_t duration_ns)
{
  RecoveryScan<int> scan;
  scan.frame_id = id;
  scan.begin_ns = kEpochNs + begin_ns;
  scan.end_ns = scan.begin_ns + duration_ns;
  scan.cloud = std::make_shared<int>(static_cast<int>(id));
  return scan;
}

// Pushes samples every step_ns, optionally inserting one gap of gap_ns at
// gap_at_ns. Returns the number of samples pushed.
void push_samples(RecoveryDataContext<int> &ctx, int64_t begin_ns, int64_t end_ns,
                  int64_t step_ns, bool include_begin = true)
{
  int64_t t = include_begin ? begin_ns : begin_ns + step_ns;
  for (; t <= end_ns; t += step_ns) check_impl(ctx.push_imu(imu_at(t)), __LINE__);
}

void push_samples_with_gap(RecoveryDataContext<int> &ctx, int64_t end_ns, int64_t step_ns,
                           int64_t gap_at_ns, int64_t gap_ns)
{
  for (int64_t t = 0; t <= end_ns; t += step_ns) {
    check_impl(ctx.push_imu(imu_at(t)), __LINE__);
    if (t == gap_at_ns && gap_ns > 0) t += gap_ns - step_ns;
  }
}

// One complete collection window: 5 frames x 100 ms, samples every 5 ms.
struct WindowResult
{
  bool ready = false;
  size_t accepted = 0;
  size_t resets = 0;
  size_t tolerated = 0;
  bool hard_discontinuity = false;
};
}  // namespace

int main()
{
  using Context = RecoveryDataContext<int>;
  constexpr int64_t kStep = 5000000LL;
  constexpr int64_t kScan = 100000000LL;

  // --- Insufficient frames -------------------------------------------------
  {
    Context insufficient;
    insufficient.configure(0.080, 5, 0.5, 4096, 32, 0.5, 0.015);
    push_samples(insufficient, 0, 400000000LL, kStep);
    for (uint64_t i = 0; i < 4; ++i)
      CHECK(insufficient.push_scan(scan_at(i + 1, i * kScan, kScan)) ==
          RecoveryScanPushResult::kAccepted);
    for (int i = 0; i < 4; ++i)
      CHECK(insufficient.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(insufficient.valid_frame_count == 4);
    CHECK(!insufficient.ready());
  }

  // --- Insufficient span ---------------------------------------------------
  {
    Context short_span;
    short_span.configure(0.080, 5, 0.5, 4096, 32, 0.5, 0.015);
    push_samples(short_span, 0, 400000000LL, kStep);
    for (uint64_t i = 0; i < 5; ++i)
      CHECK(short_span.push_scan(scan_at(i + 1, i * 80000000LL, 80000000LL)) ==
          RecoveryScanPushResult::kAccepted);
    for (int i = 0; i < 5; ++i)
      CHECK(short_span.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(short_span.valid_frame_count == 5);
    CHECK(short_span.valid_end_ns - short_span.valid_begin_ns == 400000000LL);
    CHECK(!short_span.ready());
  }

  // --- Complete window, replay, staleness, hard discontinuity --------------
  {
    Context complete;
    complete.configure(0.080, 5, 0.5, 4096, 32, 0.5, 0.015);
    push_samples(complete, 0, 500000000LL, kStep);
    for (uint64_t i = 0; i < 5; ++i)
      CHECK(complete.push_scan(scan_at(i + 1, i * kScan, kScan)) ==
          RecoveryScanPushResult::kAccepted);
    for (int i = 0; i < 5; ++i)
      CHECK(complete.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(complete.ready());
    CHECK(recovery_stamp_ns(complete.validated_scans.front().imu.back()->header.stamp) ==
        complete.validated_scans.front().scan.end_ns);
    CHECK(complete.push_scan(scan_at(5, 500000000LL, kScan)) ==
        RecoveryScanPushResult::kRejectedDuplicate);
    CHECK(complete.collect_one() == RecoveryCollectResult::kNoData);
    CHECK(complete.valid_frame_count == 5);
    CHECK(!complete.ready(Context::Clock::now() + std::chrono::seconds(1)));
    // A tolerated 20 ms gap must keep the validated window.
    complete.push_imu(imu_at(520000000LL));
    CHECK(complete.valid_frame_count == 5);
    // Only a gap beyond the hard bound invalidates it.
    complete.push_imu(imu_at(640000000LL));
    CHECK(complete.valid_frame_count == 0);
    CHECK(!complete.ready());
  }

  // --- Tolerable vs hard IMU gap ------------------------------------------
  // Gaps inside (normal, hard] must keep the validated window intact; only a
  // gap above the hard bound may reset it. 15 ms and below count as normal
  // cadence, 16..80 ms as tolerable, 81 ms as a hard discontinuity.
  {
    for (int64_t gap_ms : {10, 15, 16, 20, 40, 60, 79, 80}) {
      Context ctx;
      ctx.configure(0.080, 5, 0.5, 4096, 32, 0.5, 0.015);
      push_samples_with_gap(ctx, 520000000LL, kStep, 200000000LL, gap_ms * 1000000LL);
      size_t resets = 0;
      for (uint64_t i = 0; i < 5; ++i) {
        CHECK(ctx.push_scan(scan_at(i + 1, i * kScan, kScan)) ==
            RecoveryScanPushResult::kAccepted);
        const auto result = ctx.collect_one();
        if (result == RecoveryCollectResult::kSequenceReset) ++resets;
        CHECK(result == RecoveryCollectResult::kAccepted);
      }
      CHECK(resets == 0);
      CHECK(ctx.valid_frame_count == 5);
      CHECK(ctx.ready());
      if (gap_ms > 15) CHECK(ctx.tolerated_gaps_in_window() > 0);
    }
    // 81 ms exceeds the hard bound: the accumulated window is invalidated and
    // the sequence counter advances, so the 5-frame window cannot complete.
    Context hard;
    hard.configure(0.080, 5, 0.5, 4096, 32, 0.5, 0.015);
    push_samples_with_gap(hard, 520000000LL, kStep, 200000000LL, 81000000LL);
    const uint64_t generation_before = hard.sequence_generation;
    for (uint64_t i = 0; i < 5; ++i) {
      CHECK(hard.push_scan(scan_at(i + 1, i * kScan, kScan)) ==
          RecoveryScanPushResult::kAccepted);
      hard.collect_one();
    }
    CHECK(hard.sequence_generation > generation_before);
    CHECK(!hard.ready());
    CHECK(hard.valid_frame_count < 5);
  }

  // --- Overlap, equal endpoints, varying span, duplicates, out of order ----
  {
    Context overlap;
    overlap.configure(0.080, 5, 0.40, 4096, 16, 0.5, 0.015);
    push_samples(overlap, 0, 600000000LL, kStep);
    CHECK(overlap.push_scan(scan_at(1, 0, 100000000LL)) == RecoveryScanPushResult::kAccepted);
    CHECK(overlap.push_scan(scan_at(2, 100000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kAccepted);  // equal endpoint with frame 1
    CHECK(overlap.push_scan(scan_at(3, 180000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kAccepted);  // 20 ms overlap with frame 2
    CHECK(overlap.push_scan(scan_at(4, 280000000LL, 40000000LL)) ==
        RecoveryScanPushResult::kAccepted);  // shorter legal span
    CHECK(overlap.push_scan(scan_at(5, 320000000LL, 120000000LL)) ==
        RecoveryScanPushResult::kAccepted);
    CHECK(overlap.push_scan(scan_at(5, 320000000LL, 120000000LL)) ==
        RecoveryScanPushResult::kRejectedDuplicate);
    CHECK(overlap.push_scan(scan_at(6, 320000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kRejectedDuplicate);  // same begin stamp
    CHECK(overlap.push_scan(scan_at(7, 300000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kRejectedOutOfOrder);  // begin regresses
    CHECK(overlap.push_scan(scan_at(4, 440000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kRejectedOutOfOrder);  // frame id regresses
    CHECK(overlap.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(overlap.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(overlap.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(overlap.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(overlap.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(overlap.valid_frame_count == 5);
    CHECK(overlap.ready());
    CHECK(overlap.validated_scans[1].scan.begin_ns == overlap.validated_scans[0].scan.end_ns);
    CHECK(overlap.validated_scans[2].scan.begin_ns < overlap.validated_scans[1].scan.end_ns);
  }

  // --- Waiting for right coverage and per-scan timeout ---------------------
  {
    Context delayed;
    delayed.configure(0.080, 1, 0.05, 128, 8, 0.5, 0.015);
    CHECK(delayed.push_scan(scan_at(1, 0, kScan)) == RecoveryScanPushResult::kAccepted);
    push_samples(delayed, 0, 90000000LL, kStep);
    const auto t0 = Context::Clock::now();
    CHECK(delayed.collect_one(t0) == RecoveryCollectResult::kWaitingForImu);
    push_samples(delayed, 95000000LL, 100000000LL, kStep, false);
    CHECK(delayed.collect_one(t0 + std::chrono::milliseconds(20)) ==
        RecoveryCollectResult::kAccepted);

    Context timeout;
    timeout.configure(0.080, 1, 0.05, 128, 8, 0.1, 0.015);
    CHECK(timeout.push_scan(scan_at(1, 0, kScan)) == RecoveryScanPushResult::kAccepted);
    const auto timeout_start = Context::Clock::now();
    CHECK(timeout.collect_one(timeout_start) == RecoveryCollectResult::kWaitingForImu);
    CHECK(timeout.collect_one(timeout_start + std::chrono::milliseconds(101)) ==
        RecoveryCollectResult::kDroppedMissingCoverage);
    CHECK(timeout.push_scan(scan_at(2, 100000000LL, kScan)) == RecoveryScanPushResult::kAccepted);
    push_samples(timeout, 100000000LL, 200000000LL, kStep);
    CHECK(timeout.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(timeout.ready());
  }

  // --- Shared prefix deduplication ---------------------------------------
  {
    Context shared;
    shared.configure(0.080, 2, 0.18, 4096, 8, 0.5, 0.015);
    push_samples(shared, 0, 190000000LL, kStep);
    CHECK(shared.push_scan(scan_at(1, 0, 100000000LL)) == RecoveryScanPushResult::kAccepted);
    CHECK(shared.push_scan(scan_at(2, 90000000LL, 100000000LL)) ==
        RecoveryScanPushResult::kAccepted);  // 10 ms overlap
    CHECK(shared.collect_one() == RecoveryCollectResult::kAccepted);
    const size_t imu_after_first = shared.validated_imu.size();
    CHECK(shared.collect_one() == RecoveryCollectResult::kAccepted);
    CHECK(shared.validated_imu.size() == imu_after_first + 18);  // 90 ms new time only
    CHECK(shared.valid_frame_count == 2);
  }

  // --- Buffer bounds ------------------------------------------------------
  {
    Context bounded;
    bounded.configure(0.080, 5, 0.5, 100, 4, 0.5, 0.015);
    for (int64_t t = 0; t < 1000000000LL; t += kStep) check_impl(bounded.push_imu(imu_at(t)), __LINE__);
    for (uint64_t i = 0; i < 20; ++i) check_impl(
        bounded.push_scan(scan_at(i + 1, i * kScan, kScan)) == RecoveryScanPushResult::kAccepted,
        __LINE__);
    CHECK(bounded.received_imu.size() <= 100);
    CHECK(bounded.received_lidar.size() <= 4);

    Context bounded_by_age;
    bounded_by_age.configure(0.080, 5, 0.5, 5000, 32, 0.5, 0.015);
    push_samples(bounded_by_age, 0, 12000000000LL, kStep);
    CHECK(bounded_by_age.received_imu.size() <= 2001);
    CHECK(recovery_stamp_ns(bounded_by_age.received_imu.back()->header.stamp) -
        recovery_stamp_ns(bounded_by_age.received_imu.front()->header.stamp) <= 10000000000LL);
  }

  return 0;
}
