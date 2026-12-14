#pragma once
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <string_view>
#include <vector>

// Stage names must be string literals. Durations are inclusive wall times.
class BackendStatistics {
  using Clock = std::chrono::steady_clock;
  struct Samples {
    std::vector<double> recent;
    uint64_t n = 0, in = 0, out = 0, work = 0;
    double sum = 0, peak = std::numeric_limits<double>::lowest();
    void add(double ms, uint64_t a, uint64_t b, uint64_t c) {
      constexpr size_t capacity = 2048;
      if (recent.size() < capacity) recent.push_back(ms);
      else recent[n % capacity] = ms;
      ++n; sum += ms; peak = std::max(ms, peak); in += a; out += b; work += c;
    }
    double p95() {
      if (recent.empty()) return std::numeric_limits<double>::quiet_NaN();
      auto rank = recent.begin() + (95 * recent.size() - 1) / 100;
      std::nth_element(recent.begin(), rank, recent.end());
      return *rank;
    }
  };
public:
  enum class Event { OdomReceived, CloudReceived, ExactPair, WorkerDequeued, WorkerQueueDrop, Count };
private:
  std::mutex mutex_;
  std::map<std::string_view, Samples> stages_;
  std::array<uint64_t, static_cast<size_t>(Event::Count)> events_{};
  Clock::time_point last_ = Clock::now();
public:
  // Set before callbacks/worker start; not changed at runtime.
  bool enabled = false;
  void count(Event event, uint64_t n = 1) {
    if (!enabled) return;
    std::lock_guard<std::mutex> lock(mutex_);
    events_[static_cast<size_t>(event)] += n;
  }
  void record(std::string_view name, double ms, uint64_t in = 0, uint64_t out = 0, uint64_t work = 0) {
    if (!enabled || name.empty() || !std::isfinite(ms)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    stages_[name].add(ms, in, out, work);
  }
  struct Timer {
    BackendStatistics &stats;
    std::string_view name;
    uint64_t in = 0, out = 0, work = 0;
    Clock::time_point start;
    Timer(BackendStatistics &s, std::string_view n, uint64_t a = 0, uint64_t b = 0, uint64_t c = 0)
      : stats(s), name(n), in(a), out(b), work(c), start(s.enabled ? Clock::now() : Clock::time_point{}) {}
    Timer(const Timer &) = delete;
    Timer &operator=(const Timer &) = delete;
    void finish() {
      if (!stats.enabled || name.empty()) return;
      stats.record(name, std::chrono::duration<double, std::milli>(Clock::now() - start).count(), in, out, work);
      name = {};
    }
    ~Timer() { finish(); }
  };
  void report(rclcpp::Logger logger, size_t odoms, size_t clouds, size_t peak, size_t evicted) {
    decltype(stages_) batch;
    decltype(events_) events{};
    double seconds;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      seconds = std::chrono::duration<double>(now - last_).count();
      if (seconds <= 0.0) return;
      last_ = now;
      batch.swap(stages_);
      events.swap(events_);
    }
    const auto hz = [&](Event e) { return events[static_cast<size_t>(e)] / seconds; };
    const auto frames = batch.find("online.frame");
    RCLCPP_INFO(logger, "perf paired_hz=%.2f worker_frame_exit_hz=%.2f odom_received_hz=%.2f cloud_received_hz=%.2f worker_dequeued_hz=%.2f worker_queue_drop_hz=%.2f pending_odom=%zu pending_cloud=%zu pending_peak=%zu evicted=%zu",
        hz(Event::ExactPair), frames == batch.end() ? 0.0 : frames->second.n / seconds,
        hz(Event::OdomReceived), hz(Event::CloudReceived), hz(Event::WorkerDequeued), hz(Event::WorkerQueueDrop), odoms, clouds, peak, evicted);
    for (auto &[name, s] : batch) {
      if (!s.n) continue;
      RCLCPP_INFO(logger, "perf %s n=%llu avg_ms=%.3f p95_ms=%.3f p95_samples=%zu max_ms=%.3f sum_ms=%.3f in=%llu out=%llu work=%llu",
          name.data(), static_cast<unsigned long long>(s.n), s.sum / s.n, s.p95(), s.recent.size(), s.peak, s.sum,
          static_cast<unsigned long long>(s.in), static_cast<unsigned long long>(s.out), static_cast<unsigned long long>(s.work));
    }
  }
};