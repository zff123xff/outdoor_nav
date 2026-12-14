#include "preprocess.h"
#include "IMU_Processing.hpp"
#include "imu_trajectory_history.hpp"
#include <cstring>
#include <limits>
#include <stdexcept>

void check_impl(bool ok, int line) {
  if (!ok) throw std::runtime_error("MID360 timing regression at line " + std::to_string(line));
}
#define check(condition) check_impl((condition), __LINE__)

sensor_msgs::msg::PointCloud2::UniquePtr cloud()
{
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.stamp.sec = 1700000000;
  msg->header.stamp.nanosec = 123456789;
  msg->header.frame_id = "test_robot/livox_frame";
  msg->height = 1;
  msg->width = 4;
  msg->point_step = 26; // Driver's packed layout, including unaligned float64.
  msg->row_step = msg->width * msg->point_step;
  const char *names[] = {"x", "y", "z", "intensity", "tag", "line", "timestamp"};
  const uint32_t offsets[] = {0, 4, 8, 12, 16, 17, 18};
  for (int i = 0; i < 7; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i]; f.offset = offsets[i]; f.count = 1;
    f.datatype = i < 4 ? f.FLOAT32 : (i < 6 ? f.UINT8 : f.FLOAT64);
    msg->fields.push_back(f);
  }
  msg->data.resize(msg->row_step);
  const double start = static_cast<double>(rclcpp::Time(msg->header.stamp).nanoseconds());
  const double offsets_ns[] = {0, 80000000, 100000000, 20000000};
  for (size_t i = 0; i < 4; ++i) {
    const float x = i == 2 ? 0.0f : static_cast<float>(i + 1);
    const float intensity = static_cast<float>(10 + i);
    const double stamp = start + offsets_ns[i];
    auto *data = msg->data.data() + i * msg->point_step;
    std::memcpy(data, &x, sizeof(x));
    std::memcpy(data + 12, &intensity, sizeof(intensity));
    data[17] = 255; // Time must not depend on a line index or index N_SCANS.
    std::memcpy(data + 18, &stamp, sizeof(stamp));
  }
  return msg;
}

int main()
{
  auto run_history_overlap = [](int overlap_ms) {
    ImuTrajectoryHistory history;
    history.set_limits(0.5, 256);
    constexpr int64_t epoch_ns = 1700000000000000000LL;
    auto make_node = [&](int64_t t_ns) {
      ImuTrajectoryHistory::Node node;
      node.time_ns = epoch_ns + t_ns;
      const double t = static_cast<double>(t_ns) * 1e-9;
      node.position = Eigen::Vector3d(t, 0.5 * t * t, 0.0);
      node.velocity = Eigen::Vector3d(1.0, t, 0.0);
      node.acceleration_world = Eigen::Vector3d(0.0, 1.0, 0.0);
      node.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * t, Eigen::Vector3d::UnitZ()));
      node.angular_velocity_body = Eigen::Vector3d(0.0, 0.0, 0.2);
      return node;
    };
    for (int64_t t = 0; t <= 100000000; t += 5000000) check(history.append(make_node(t)));
    size_t covered = 0, rejected_for_missing_history = 0;
    for (int frame = 1; frame < 100; ++frame) {
      const int64_t begin = static_cast<int64_t>(frame) * (100 - overlap_ms) * 1000000LL;
      const int64_t end = begin + 100000000LL;
      for (int64_t t = history.end_ns() - epoch_ns + 5000000LL; t <= end; t += 5000000LL)
        check(history.append(make_node(t)));
      check(history.end_ns() == epoch_ns + end);
      // Full trajectory coverage means every sampled point across the scan is
      // queryable, including its overlapped prefix.
      for (int64_t t = begin; t <= end; t += 5000000LL) {
        ImuTrajectoryHistory::Node pose;
        if (history.query(epoch_ns + t, pose)) ++covered;
        else ++rejected_for_missing_history;
      }
    }
    check(covered == static_cast<size_t>(99 * 21));
    check(rejected_for_missing_history == 0);
    return history;
  };

  // Both required overlap cadences exercise the same cache/query code used by
  // production deskew, for 100 consecutive scans each.
  run_history_overlap(5);
  auto overlap20 = run_history_overlap(20);

  // Exercise the production propagation-interval clipping for 100 scans at
  // each overlap cadence. The main filter advances only over the forward gap
  // from its exact previous endpoint; overlapped time is never re-integrated.
  for (const int step_ms : {95, 80}) {
    int64_t state_ns = 100000000LL;
    for (int frame = 1; frame <= 100; ++frame) {
      const int64_t end_ns = 100000000LL + static_cast<int64_t>(frame) * step_ms * 1000000LL;
      int64_t summed_ns = 0;
      int64_t cursor_ns = state_ns;
      for (int64_t a_ns = state_ns; a_ns < end_ns + 5000000LL; a_ns += 5000000LL) {
        const int64_t b_ns = a_ns + 5000000LL;
        int64_t from_ns = 0, to_ns = 0;
        if (clip_mid360_imu_interval(a_ns, b_ns, state_ns, end_ns, from_ns, to_ns)) {
          check(to_ns > from_ns);
          check(from_ns == cursor_ns);
          summed_ns += to_ns - from_ns;
          cursor_ns = to_ns;
        }
      }
      check(summed_ns == end_ns - state_ns);
      check(cursor_ns == end_ns);
      state_ns = end_ns;
    }
  }

  // A successful posterior correction rigidly aligns the endpoint while
  // retaining a continuous, queryable historical trajectory.
  const auto old_end = overlap20.nodes().back();
  const Eigen::Quaterniond correction(Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d translation(0.12, -0.04, 0.01);
  const Eigen::Quaterniond posterior_rotation = correction * old_end.rotation;
  const Eigen::Vector3d posterior_position = correction * old_end.position + translation;
  const Eigen::Vector3d posterior_velocity = correction * old_end.velocity;
  check(overlap20.align_endpoint(posterior_rotation, posterior_position, posterior_velocity));
  check((overlap20.nodes().back().position - posterior_position).norm() < 1e-9);
  check(overlap20.nodes().back().rotation.angularDistance(posterior_rotation) < 1e-9);
  int64_t query_begin = 0;
  check(overlap20.query_begin_ns(query_begin));
  for (size_t i = 1; i < overlap20.size(); ++i) {
    const auto &a = overlap20.nodes()[i - 1];
    const auto &b = overlap20.nodes()[i];
    check(b.time_ns > a.time_ns);
    ImuTrajectoryHistory::Node left, right;
    if (a.time_ns >= query_begin) {
      check(overlap20.query(a.time_ns, left) && overlap20.query(b.time_ns, right));
      check((left.position - a.position).norm() < 1e-9);
      check((right.position - b.position).norm() < 1e-9);
    } else {
      check(!overlap20.query(a.time_ns, left)); // Retained only as the pre-cutoff bracket node.
    }
  }

  // Missing historical coverage degrades locally: later points remain usable.
  ImuTrajectoryHistory insufficient;
  insufficient.set_limits(0.5, 256);
  for (int64_t t = 80000000; t <= 100000000; t += 5000000) {
    ImuTrajectoryHistory::Node node;
    node.time_ns = t;
    node.position.x() = static_cast<double>(t) * 1e-9;
    node.velocity.x() = 1.0;
    check(insufficient.append(node));
  }
  ImuTrajectoryHistory::Node query;
  check(!insufficient.query(50000000, query));
  check(insufficient.query(90000000, query));

  // Both age and node count stay bounded after a long run, and cache insertion
  // rejects reverse time rather than implying a reverse ESKF integration.
  ImuTrajectoryHistory bounded;
  bounded.set_limits(0.5, 100);
  for (int64_t t = 0; t <= 5000000000LL; t += 5000000LL) {
    ImuTrajectoryHistory::Node node;
    node.time_ns = t;
    node.position.x() = static_cast<double>(t) * 1e-9;
    node.velocity.x() = 1.0;
    check(bounded.append(node));
  }
  check(bounded.size() <= 100);
  check(bounded.end_ns() - bounded.begin_ns() <= 505000000LL); // One pre-cutoff bracket node is retained.
  const auto end_before_reverse = bounded.end_ns();
  ImuTrajectoryHistory::Node reverse_node;
  reverse_node.time_ns = end_before_reverse - 1;
  check(!bounded.append(reverse_node));
  check(bounded.end_ns() == end_before_reverse);
  bounded.clear();
  check(bounded.size() == 0);
  check(!bounded.query(end_before_reverse, query));

  Preprocess pre;
  pre.set(false, MID360, 0.5, 3);
  pre.SCAN_RATE = 10;
  pre.time_unit = SEC; // MID360 wire units must override generic time-unit configuration.
  PointCloudXYZI::Ptr out(new PointCloudXYZI);
  auto msg = cloud();
  pre.process(msg, out);
  check(out->size() == 2); // point_filter_num=3 keeps raw points 0 and 3.
  check(std::abs(pre.mid360_scan_duration_ms - 100.0) < 0.001);
  check(out->points[0].curvature == 0.0f);
  check(std::abs(out->points[1].curvature - 20.0f) < 0.001);
  check(out->points[1].x == 4.0f && out->points[1].intensity == 13.0f);

  auto reject = [&](sensor_msgs::msg::PointCloud2::UniquePtr bad) {
    pre.process(bad, out);
    check(out->empty() && pre.mid360_scan_duration_ms < 0.0 && !pre.given_offset_time);
  };
  msg = cloud(); msg->fields.pop_back(); reject(std::move(msg));
  msg = cloud(); msg->fields.back().datatype = sensor_msgs::msg::PointField::FLOAT32;
  reject(std::move(msg));
  msg = cloud(); msg->fields.back().count = 2; reject(std::move(msg));
  msg = cloud(); msg->data.pop_back(); reject(std::move(msg));
  for (double value : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(), 100000000.0}) {
    msg = cloud();
    std::memcpy(msg->data.data() + 2 * 26 + 18, &value, sizeof(value));
    pre.process(msg, out);
    check(!out->empty() && pre.given_offset_time &&
          pre.mid360_scan_duration_ms > 0.0); // Keep valid points; don't reject the entire scan.
  }
  for (double offset : {-1000000.0, 300000000.0}) {
    msg = cloud();
    const double value = static_cast<double>(rclcpp::Time(msg->header.stamp).nanoseconds()) + offset;
    std::memcpy(msg->data.data() + 26 + 18, &value, sizeof(value));
    pre.process(msg, out);
    check(!out->empty() && pre.given_offset_time && pre.mid360_scan_duration_ms > 0.0);
  }
  msg = cloud();
  // A short valid frame must retain its true duration (no mean-scan replacement).
  const double start = static_cast<double>(rclcpp::Time(msg->header.stamp).nanoseconds());
  for (size_t i = 0; i < 4; ++i) {
    const double value = start + i * 1000000.0;
    std::memcpy(msg->data.data() + i * 26 + 18, &value, sizeof(value));
  }
  pre.process(msg, out);
  check(!out->empty() && std::abs(pre.mid360_scan_duration_ms - 3.0) < 0.001);

  // A geometrically unusable scan still has a valid time interval and must
  // reach FAST-LIO so IMU propagation can advance without a LiDAR update.
  pre.set(false, MID360, 100.0, 3);
  pre.process(msg, out);
  check(out->empty() && pre.given_offset_time &&
        std::abs(pre.mid360_scan_duration_ms - 3.0) < 0.001);

  // The synchronization candidate must retain a real IMU sample after scan end
  // so Process can interpolate the exact endpoint without extrapolating.
  MeasureGroup candidate;
  candidate.lidar_beg_time = 1700000000.0;
  candidate.lidar_end_time = candidate.lidar_beg_time + 0.100;
  candidate.lidar_beg_time_ns = 1700000000000000000LL;
  candidate.lidar_end_time_ns = candidate.lidar_beg_time_ns + 100000000LL;
  for (const int offset_ms : {0, 50, 105}) {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    const int64_t stamp_ns = 1700000000000000000LL + static_cast<int64_t>(offset_ms) * 1000000LL;
    imu->header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
    imu->header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
    candidate.imu.push_back(imu);
  }
  ImuPropagationContext validation_context;
  auto timing = validate_mid360_imu_timing(candidate, validation_context, false,
      MID360_IMU_MAX_SAMPLE_GAP_S);
  check((timing.status == ImuTimingStatus::kNormal ||
      timing.status == ImuTimingStatus::kSmallGap) && timing.propagation_valid);
  candidate.imu.clear();
  candidate.lidar_beg_time_ns = 1700000000000000000LL;
  candidate.lidar_end_time_ns = candidate.lidar_beg_time_ns + 100000000LL;
  for (const int offset_ms : {0, 50, 160}) {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    const int64_t stamp_ns = 1700000000000000000LL + static_cast<int64_t>(offset_ms) * 1000000LL;
    imu->header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
    imu->header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
    candidate.imu.push_back(imu);
  }
  timing = validate_mid360_imu_timing(candidate, validation_context, false,
      MID360_IMU_MAX_SAMPLE_GAP_S);
  check(timing.status == ImuTimingStatus::kTimeDiscontinuity);

  // Core overlap regression: 100 consecutive 100 ms scans begin every 95 ms.
  // Every frame must pass timing validation while propagation endpoints advance
  // monotonically and the right bracket remains available to the next frame.
  int accepted_overlap_frames = 0;
  int64_t previous_imu_ns = 0;
  int64_t previous_end_ns = 0;
  for (int frame = 0; frame < 100; ++frame) {
    const int64_t end_ns = 1700000000000000000LL + (100 + frame * 95) * 1000000LL;
    MeasureGroup overlap;
    overlap.lidar_beg_time = 1700000000.0 + frame * 0.095;
    overlap.lidar_end_time = 1700000000.0 + (100 + frame * 95) * 1e-3;
    overlap.lidar_beg_time_ns = 1700000000000000000LL + static_cast<int64_t>(frame) * 95000000LL;
    overlap.lidar_end_time_ns = end_ns;
    overlap.imu.clear();
    int64_t first_ns = frame == 0 ? end_ns - 100000000LL : previous_imu_ns + 5000000LL;
    for (int64_t sample_ns = first_ns; sample_ns <= end_ns + 5000000LL; sample_ns += 5000000LL) {
      auto imu = std::make_shared<sensor_msgs::msg::Imu>();
      imu->header.stamp.sec = static_cast<int32_t>(sample_ns / 1000000000LL);
      imu->header.stamp.nanosec = static_cast<uint32_t>(sample_ns % 1000000000LL);
      overlap.imu.push_back(imu);
    }
    const bool initialized = frame != 0;
    if (initialized) {
      validation_context.integration_end_ns = previous_end_ns;
      auto previous_imu = std::make_shared<sensor_msgs::msg::Imu>();
      previous_imu->header.stamp.sec =
          static_cast<int32_t>(previous_imu_ns / 1000000000LL);
      previous_imu->header.stamp.nanosec =
          static_cast<uint32_t>(previous_imu_ns % 1000000000LL);
      validation_context.last_imu = previous_imu;
      validation_context.has_imu_reference = true;
    }
    timing = validate_mid360_imu_timing(overlap, validation_context, initialized,
        MID360_IMU_MAX_SAMPLE_GAP_S);
    check(timing.status == ImuTimingStatus::kNormal && timing.propagation_valid);
    ++accepted_overlap_frames;
    previous_imu_ns = end_ns;
    previous_end_ns = end_ns;
  }
  check(accepted_overlap_frames == 100);

  auto make_imu = [](int64_t stamp_ns, double ax = 0.0, double ay = 0.0,
                     double az = G_m_s2) {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
    imu->header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
    imu->linear_acceleration.x = ax;
    imu->linear_acceleration.y = ay;
    imu->linear_acceleration.z = az;
    return imu;
  };
  auto make_filter = []() {
    FastLioFilter filter;
    double limits[23] = {};
    filter.init_dyn_runtime_share(get_f, df_dx, df_dw, 1, limits);
    state_ikfom state = filter.get_x();
    state.grav = S2(V3D(0.0, 0.0, -G_m_s2));
    filter.change_x(state);
    auto covariance = filter.get_P();
    covariance.setIdentity();
    filter.change_P(covariance);
    return filter;
  };
  constexpr int64_t base_ns = 1800000000000000000LL;

  // Gap classification uses the complete interval between physical samples.
  check(classify_imu_gap(5000000LL) == ImuGapLevel::kNormal);
  check(classify_imu_gap(10000000LL) == ImuGapLevel::kNormal);
  check(classify_imu_gap(15000000LL) == ImuGapLevel::kNormal);
  for (int ms : {20, 40, 60, 80})
    check(classify_imu_gap(static_cast<int64_t>(ms) * 1000000LL) ==
        ImuGapLevel::kTolerableGap);
  check(classify_imu_gap(80000001LL) == ImuGapLevel::kDiscontinuity);

  V3D interpolated_acc, interpolated_gyr;
  auto interpolation_left = make_imu(base_ns, 0.0, 0.0, G_m_s2);
  auto interpolation_right = make_imu(base_ns + 40000000LL, 4.0, 2.0, G_m_s2);
  interpolation_right->angular_velocity.z = 2.0;
  check(interpolate_imu_measurement(interpolation_left, interpolation_right,
      base_ns + 20000000LL, interpolated_acc, interpolated_gyr));
  check(std::abs(interpolated_acc.x() - 2.0) < 1e-12 &&
      std::abs(interpolated_acc.y() - 1.0) < 1e-12 &&
      std::abs(interpolated_gyr.z() - 1.0) < 1e-12);
  check(!interpolate_imu_measurement(interpolation_left, interpolation_right,
      base_ns - 1, interpolated_acc, interpolated_gyr));
  check(!interpolate_imu_measurement(interpolation_left,
      make_imu(base_ns + 80000001LL), base_ns + 1000000LL,
      interpolated_acc, interpolated_gyr));

  auto timing_for_offsets = [&](std::initializer_list<int> offsets_ms) {
    MeasureGroup group;
    group.lidar_beg_time_ns = base_ns;
    group.lidar_end_time_ns = base_ns +
        static_cast<int64_t>(*std::prev(offsets_ms.end())) * 1000000LL;
    for (int ms : offsets_ms) group.imu.push_back(make_imu(base_ns + ms * 1000000LL));
    ImuPropagationContext empty_context;
    return validate_mid360_imu_timing(group, empty_context, false);
  };
  for (int ms : {5, 10, 15})
    check(timing_for_offsets({0, ms}).status == ImuTimingStatus::kNormal);
  for (int ms : {20, 40, 60, 80}) {
    const auto gap_timing = timing_for_offsets({0, ms});
    check(gap_timing.status == ImuTimingStatus::kSmallGap &&
        gap_timing.has_tolerable_gap && !gap_timing.has_discontinuity &&
        gap_timing.max_sample_gap_ns == static_cast<int64_t>(ms) * 1000000LL);
  }
  const auto mixed_timing = timing_for_offsets({0, 5, 25, 65, 125});
  check(mixed_timing.status == ImuTimingStatus::kSmallGap &&
      mixed_timing.gap_intervals.size() == 3 && mixed_timing.max_sample_gap_ns == 60000000LL);
  const auto late_discontinuity = timing_for_offsets({0, 20, 101});
  check(late_discontinuity.status == ImuTimingStatus::kTimeDiscontinuity &&
      late_discontinuity.has_tolerable_gap && late_discontinuity.has_discontinuity &&
      late_discontinuity.gap_intervals.size() == 1 &&
      late_discontinuity.discontinuity_intervals.size() == 1);
  MeasureGroup duplicate_stamps;
  duplicate_stamps.lidar_beg_time_ns = base_ns;
  duplicate_stamps.lidar_end_time_ns = base_ns + 5000000LL;
  duplicate_stamps.imu.push_back(make_imu(base_ns));
  duplicate_stamps.imu.push_back(make_imu(base_ns));
  duplicate_stamps.imu.push_back(make_imu(base_ns + 5000000LL));
  ImuPropagationContext duplicate_context;
  check(validate_mid360_imu_timing(duplicate_stamps, duplicate_context, false).status ==
      ImuTimingStatus::kInvalidImuSequence);

  // If one 60 ms physical gap is split at a LiDAR boundary, both the
  // equivalent missing duration and dt^2*Q_extra budget are conserved.
  const Eigen::Matrix<double, 12, 12> zero_Q =
      Eigen::Matrix<double, 12, 12>::Zero();
  const auto whole_gap_Q = compute_gap_process_noise(
      zero_Q, 60000000LL, 60000000LL, 15000000LL, 0.01, 0.25);
  const auto first_gap_Q = compute_gap_process_noise(
      zero_Q, 60000000LL, 20000000LL, 15000000LL, 0.01, 0.25);
  const auto second_gap_Q = compute_gap_process_noise(
      zero_Q, 60000000LL, 40000000LL, 15000000LL, 0.01, 0.25);
  const double whole_missing_s = 0.045;
  const double first_missing_s = 0.045 * 20.0 / 60.0;
  const double second_missing_s = 0.045 * 40.0 / 60.0;
  check(std::abs(first_missing_s + second_missing_s - whole_missing_s) < 1e-15);
  const double whole_acc_budget = 0.060 * 0.060 * whole_gap_Q(3, 3);
  const double split_acc_budget = 0.020 * 0.020 * first_gap_Q(3, 3) +
      0.040 * 0.040 * second_gap_Q(3, 3);
  const double whole_gyr_budget = 0.060 * 0.060 * whole_gap_Q(0, 0);
  const double split_gyr_budget = 0.020 * 0.020 * first_gap_Q(0, 0) +
      0.040 * 0.040 * second_gap_Q(0, 0);
  check(std::abs(whole_acc_budget - split_acc_budget) < 1e-15);
  check(std::abs(whole_gyr_budget - split_gyr_budget) < 1e-15);
  const auto tiny_dt_Q = compute_gap_process_noise(
      zero_Q, 60000000LL, 1LL, 15000000LL, 0.01, 0.25);
  check(tiny_dt_Q.allFinite());
  check(std::abs(1e-18 * tiny_dt_Q(3, 3) - 0.25 * 0.045 / 60000000.0) < 1e-24);

  // Normal 5 ms propagation remains the original single-step trapezoidal
  // predict with the unmodified process-noise matrix.
  ImuProcess normal_process;
  FastLioFilter normal_filter = make_filter();
  FastLioFilter normal_reference = normal_filter;
  auto &normal_context = normal_process.propagation_context();
  normal_context.integration_end_ns = base_ns;
  normal_context.last_imu = make_imu(base_ns);
  normal_context.has_imu_reference = true;
  normal_context.mean_acc = V3D(0.0, 0.0, G_m_s2);
  MeasureGroup normal_group;
  normal_group.lidar_beg_time_ns = base_ns;
  normal_group.lidar_end_time_ns = base_ns + 5000000LL;
  normal_group.imu.push_back(make_imu(base_ns + 5000000LL));
  const auto normal_timing = validate_mid360_imu_timing(
      normal_group, normal_context, true);
  Eigen::Matrix<double, 12, 12> normal_Q = process_noise_cov();
  normal_Q.block<3, 3>(0, 0).diagonal() = normal_context.cov_gyr;
  normal_Q.block<3, 3>(3, 3).diagonal() = normal_context.cov_acc;
  normal_Q.block<3, 3>(6, 6).diagonal() = normal_context.cov_bias_gyr;
  normal_Q.block<3, 3>(9, 9).diagonal() = normal_context.cov_bias_acc;
  input_ikfom normal_input{};
  normal_input.acc = V3D(0.0, 0.0, G_m_s2);
  normal_input.gyro.setZero();
  double normal_dt = 0.005;
  normal_reference.predict(normal_dt, normal_Q, normal_input);
  const auto normal_result = normal_process.propagate_imu_to(
      normal_filter, normal_timing, normal_group.lidar_end_time_ns);
  check(normal_result.success && normal_result.quality == ImuPropagationQuality::kNormal);
  check((normal_filter.get_x().pos - normal_reference.get_x().pos).norm() < 1e-15);
  check((normal_filter.get_x().vel - normal_reference.get_x().vel).norm() < 1e-15);
  check((normal_filter.get_P() - normal_reference.get_P()).norm() < 1e-15);

  // Exercise the same physical gap across two propagation transactions. The
  // complete 60 ms interval remains the quality basis in both transactions;
  // only the actual unintegrated overlap is advanced each time.
  ImuProcess split_gap_process;
  FastLioFilter split_gap_filter = make_filter();
  auto &split_context = split_gap_process.propagation_context();
  split_context.integration_end_ns = base_ns;
  split_context.last_imu = make_imu(base_ns);
  split_context.has_imu_reference = true;
  split_context.mean_acc = V3D(0.0, 0.0, G_m_s2);
  MeasureGroup split_first;
  split_first.lidar_beg_time_ns = base_ns;
  split_first.lidar_end_time_ns = base_ns + 20000000LL;
  split_first.imu.push_back(make_imu(base_ns + 60000000LL));
  auto split_timing = validate_mid360_imu_timing(split_first, split_context, true);
  check(split_timing.max_sample_gap_ns == 60000000LL && split_timing.has_tolerable_gap);
  const auto split_first_result = split_gap_process.propagate_imu_to(
      split_gap_filter, split_timing, split_first.lidar_end_time_ns);
  check(split_first_result.success &&
      split_first_result.quality == ImuPropagationQuality::kTolerableGap);
  MeasureGroup split_second = split_first;
  split_second.lidar_beg_time_ns = base_ns + 20000000LL;
  split_second.lidar_end_time_ns = base_ns + 60000000LL;
  split_timing = validate_mid360_imu_timing(split_second, split_context, true);
  check(split_timing.max_sample_gap_ns == 60000000LL && split_timing.has_tolerable_gap);
  const auto split_second_result = split_gap_process.propagate_imu_to(
      split_gap_filter, split_timing, split_second.lidar_end_time_ns);
  check(split_second_result.success && split_context.integration_end_ns == base_ns + 60000000LL);
  check(split_context.history.nodes().size() == 3);
  check(split_context.raw_imu_history.size() == 2); // Only the two physical samples.

  const state_ikfom split_state_before_rejection = split_gap_filter.get_x();
  const auto split_covariance_before_rejection = split_gap_filter.get_P();
  const size_t split_history_before_rejection = split_context.history.size();
  MeasureGroup severe_after_split;
  severe_after_split.lidar_beg_time_ns = base_ns + 60000000LL;
  severe_after_split.lidar_end_time_ns = base_ns + 70000000LL;
  severe_after_split.imu.push_back(make_imu(base_ns + 141000000LL));
  const auto severe_timing = validate_mid360_imu_timing(
      severe_after_split, split_context, true);
  check(severe_timing.status == ImuTimingStatus::kTimeDiscontinuity &&
      severe_timing.max_sample_gap_ns == 81000000LL);
  const auto severe_result = split_gap_process.propagate_imu_to(
      split_gap_filter, severe_timing, severe_after_split.lidar_end_time_ns);
  check(!severe_result.success);
  check((split_gap_filter.get_x().pos - split_state_before_rejection.pos).norm() == 0.0);
  check((split_gap_filter.get_P() - split_covariance_before_rejection).norm() == 0.0);
  check(split_context.integration_end_ns == base_ns + 60000000LL &&
      split_context.history.size() == split_history_before_rejection);

  MeasureGroup gap_deskew_scan;
  gap_deskew_scan.lidar.reset(new PointCloudXYZI());
  gap_deskew_scan.lidar_beg_time_ns = base_ns;
  gap_deskew_scan.lidar_end_time_ns = base_ns + 60000000LL;
  for (float offset_ms : {0.0f, 5.0f, 10.0f, 15.0f, 20.0f}) {
    PointType point; point.x = 1.0f; point.curvature = offset_ms;
    gap_deskew_scan.lidar->push_back(point);
  }
  PointCloudXYZI gap_deskewed;
  const int64_t split_committed_ns = split_context.integration_end_ns;
  const auto gap_deskew = split_gap_process.deskew_lidar_scan(
      gap_deskew_scan, split_gap_filter, gap_deskewed);
  check(gap_deskew.success && !gap_deskew.lidar_usable &&
      gap_deskew.rejected_for_gap_quality &&
      split_context.integration_end_ns == split_committed_ns);

  ImuDegradationGuard degradation_guard;
  degradation_guard.configure(0.5, 3);
  check(!degradation_guard.note(base_ns));
  check(!degradation_guard.note(base_ns + 100000000LL));
  check(degradation_guard.note(base_ns + 200000000LL));
  degradation_guard.reset();
  check(!degradation_guard.note(base_ns));
  check(degradation_guard.note(base_ns + 500000000LL));

  // Production propagation and deskew are independent: propagation commits
  // first, then deskew only queries the trajectory (including overlap history).
  ImuProcess process;
  FastLioFilter filter = make_filter();
  PointCloudXYZI::Ptr warmup_cloud(new PointCloudXYZI());
  for (int frame = 0; frame < 5; ++frame) {
    MeasureGroup warmup;
    warmup.lidar.reset(new PointCloudXYZI());
    warmup.lidar_beg_time_ns = base_ns - (100 - frame * 10) * 1000000LL;
    warmup.lidar_end_time_ns = warmup.lidar_beg_time_ns + 10000000LL;
    warmup.lidar_beg_time = static_cast<double>(warmup.lidar_beg_time_ns) * 1e-9;
    warmup.lidar_end_time = static_cast<double>(warmup.lidar_end_time_ns) * 1e-9;
    warmup.imu.push_back(make_imu(warmup.lidar_beg_time_ns));
    warmup.imu.push_back(make_imu(warmup.lidar_end_time_ns));
    check(process.Process(warmup, filter, warmup_cloud, true).result ==
        ImuProcessResult::kInitializing);
  }
  auto &context = process.propagation_context();
  context.history.clear();
  context.raw_imu_history.clear();
  context.integration_end_ns = base_ns;
  context.last_imu = make_imu(base_ns);
  context.has_imu_reference = true;
  context.mean_acc = V3D(0.0, 0.0, G_m_s2);
  MeasureGroup propagation_meas;
  propagation_meas.lidar_beg_time_ns = base_ns;
  propagation_meas.lidar_end_time_ns = base_ns + 20000000LL;
  propagation_meas.lidar.reset(new PointCloudXYZI());
  for (int ms : {5, 10, 15, 20})
    propagation_meas.imu.push_back(make_imu(base_ns + ms * 1000000LL));
  auto propagation_timing = validate_mid360_imu_timing(
      propagation_meas, context, true, MID360_IMU_MAX_SAMPLE_GAP_S);
  check(propagation_timing.propagation_valid);
  const auto propagation = process.propagate_imu_to(
      filter, propagation_timing, propagation_meas.lidar_end_time_ns);
  check(propagation.success && propagation.committed_time_ns == base_ns + 20000000LL);
  check(context.integration_end_ns == propagation.committed_time_ns);
  check(imu_stamp_ns(context.last_imu) == propagation.committed_time_ns);
  check(context.history.end_ns() == propagation.committed_time_ns);
  for (float offset_ms : {0.0f, 5.0f, 10.0f, 15.0f, 20.0f}) {
    PointType point;
    point.x = 1.0f; point.curvature = offset_ms;
    propagation_meas.lidar->push_back(point);
  }
  PointCloudXYZI deskewed;
  const auto deskew = process.deskew_lidar_scan(propagation_meas, filter, deskewed);
  check(deskew.success && deskew.lidar_usable && deskewed.size() == 5);

  // A scan with no usable points is prediction-only; the following frame
  // starts at the committed endpoint rather than integrating it again.
  MeasureGroup empty_scan;
  empty_scan.lidar.reset(new PointCloudXYZI());
  empty_scan.lidar_beg_time_ns = base_ns + 20000000LL;
  empty_scan.lidar_end_time_ns = base_ns + 30000000LL;
  empty_scan.imu.push_back(make_imu(base_ns + 25000000LL));
  empty_scan.imu.push_back(make_imu(base_ns + 30000000LL));
  const auto prediction_only = process.Process(empty_scan, filter,
      std::make_shared<PointCloudXYZI>(), true);
  check(prediction_only.result == ImuProcessResult::kPredictionOnly);
  check(prediction_only.committed_time_ns == base_ns + 30000000LL);
  MeasureGroup next_scan = empty_scan;
  next_scan.lidar_beg_time_ns = base_ns + 30000000LL;
  next_scan.lidar_end_time_ns = base_ns + 40000000LL;
  next_scan.imu.clear();
  next_scan.imu.push_back(make_imu(base_ns + 35000000LL));
  next_scan.imu.push_back(make_imu(base_ns + 40000000LL));
  const auto next_timing = validate_mid360_imu_timing(next_scan, context, true,
      MID360_IMU_MAX_SAMPLE_GAP_S);
  check(next_timing.integration_begin_ns == prediction_only.committed_time_ns);
  check(process.propagate_imu_to(filter, next_timing,
      next_scan.lidar_end_time_ns).success);
  check(context.integration_end_ns == base_ns + 40000000LL);

  // Missing overlap history drops only affected points and does not undo the
  // already committed prediction.
  MeasureGroup partial_history_scan = next_scan;
  partial_history_scan.lidar_beg_time_ns = base_ns - 5000000LL;
  partial_history_scan.lidar.reset(new PointCloudXYZI());
  for (float offset_ms : {0.0f, 5.0f, 25.0f, 30.0f, 35.0f, 40.0f, 45.0f}) {
    PointType point;
    point.x = 1.0f; point.curvature = offset_ms;
    partial_history_scan.lidar->push_back(point);
  }
  const int64_t committed_before_deskew = context.integration_end_ns;
  const auto partial_deskew = process.deskew_lidar_scan(
      partial_history_scan, filter, deskewed);
  check(partial_deskew.success && partial_deskew.lidar_usable);
  check(partial_deskew.valid_points < partial_history_scan.lidar->size());
  check(context.integration_end_ns == committed_before_deskew);

  // A numerical failure after at least one predict restores state, covariance,
  // context endpoint, boundary reference, and trajectory atomically.
  ImuProcess rollback_process;
  FastLioFilter rollback_filter = make_filter();
  auto &rollback_context = rollback_process.propagation_context();
  rollback_context.integration_end_ns = base_ns;
  rollback_context.last_imu = make_imu(base_ns);
  rollback_context.has_imu_reference = true;
  rollback_context.mean_acc = V3D(0.0, 0.0, G_m_s2);
  MeasureGroup failing;
  failing.lidar_beg_time_ns = base_ns;
  failing.lidar_end_time_ns = base_ns + 15000000LL;
  failing.imu.push_back(make_imu(base_ns + 5000000LL));
  failing.imu.push_back(make_imu(base_ns + 10000000LL,
      std::numeric_limits<double>::max(), 0.0, G_m_s2));
  failing.imu.push_back(make_imu(base_ns + 15000000LL,
      std::numeric_limits<double>::max(), 0.0, G_m_s2));
  const auto failing_timing = validate_mid360_imu_timing(
      failing, rollback_context, true, MID360_IMU_MAX_SAMPLE_GAP_S);
  const state_ikfom rollback_state = rollback_filter.get_x();
  const auto rollback_covariance = rollback_filter.get_P();
  const size_t rollback_history_size = rollback_context.history.size();
  const auto failed = rollback_process.propagate_imu_to(
      rollback_filter, failing_timing, failing.lidar_end_time_ns);
  check(!failed.success && failed.numerical_failure);
  check((rollback_filter.get_x().pos - rollback_state.pos).norm() == 0.0);
  check((rollback_filter.get_P() - rollback_covariance).norm() == 0.0);
  check(rollback_context.integration_end_ns == base_ns);
  check(imu_stamp_ns(rollback_context.last_imu) == base_ns);
  check(rollback_context.history.size() == rollback_history_size);
  const auto failed_again = rollback_process.propagate_imu_to(
      rollback_filter, failing_timing, failing.lidar_end_time_ns);
  check(!failed_again.success && rollback_context.integration_end_ns == base_ns);

  // Queue boundary contract: exact endpoint samples are committed, while the
  // first future right bracket is retained.
  std::deque<ImuMessagePtr> consumption_queue;
  consumption_queue.push_back(make_imu(base_ns));
  consumption_queue.push_back(make_imu(base_ns + 10000000LL));
  consumption_queue.push_back(make_imu(base_ns + 15000000LL));
  check(imu_samples_committed_through(consumption_queue,
      base_ns + 10000000LL) == 2);
  check(imu_stamp_ns(consumption_queue[2]) > base_ns + 10000000LL);

  // Initialization reports the real last sample it used, not the scan end or
  // the future right bracket.
  ImuProcess initializing_process;
  FastLioFilter initializing_filter = make_filter();
  MeasureGroup initializing;
  initializing.lidar.reset(new PointCloudXYZI());
  initializing.lidar_beg_time_ns = base_ns;
  initializing.lidar_end_time_ns = base_ns + 12000000LL;
  initializing.lidar_beg_time = static_cast<double>(base_ns) * 1e-9;
  initializing.lidar_end_time = static_cast<double>(base_ns + 12000000LL) * 1e-9;
  initializing.imu.push_back(make_imu(base_ns));
  initializing.imu.push_back(make_imu(base_ns + 10000000LL));
  initializing.imu.push_back(make_imu(base_ns + 15000000LL));
  PointCloudXYZI::Ptr initializing_cloud(new PointCloudXYZI());
  const auto initializing_output = initializing_process.Process(
      initializing, initializing_filter, initializing_cloud, true);
  check(initializing_output.result == ImuProcessResult::kInitializing);
  check(initializing_output.committed_time_ns == base_ns + 10000000LL);
}
