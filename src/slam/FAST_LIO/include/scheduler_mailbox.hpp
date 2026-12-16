#pragma once
#include <chrono>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace fast_lio_scheduler {
enum class SensorKind { lidar, imu };

// A single ordered ingress queue. A full queue is a latched fault, never a
// silent IMU drop. The owner swaps out a batch before touching estimator state.
template<class Payload>
class SensorInbox {
public:
  using Clock = std::chrono::steady_clock;
  struct Event { Payload payload; Clock::time_point received; };
  struct Batch {
    std::deque<Event> events;
    std::size_t lidar = 0, imu = 0;
    bool fault = false;
  };
  SensorInbox(std::size_t lidar_limit, std::size_t imu_limit)
    : lidar_limit_(lidar_limit), imu_limit_(imu_limit) {}
  bool push(SensorKind kind, Payload payload, Clock::time_point received = Clock::now()) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & count = kind == SensorKind::lidar ? pending_.lidar : pending_.imu;
    const auto limit = kind == SensorKind::lidar ? lidar_limit_ : imu_limit_;
    if (pending_.fault || count >= limit) {
      pending_.fault = true;
      return false;
    }
    pending_.events.push_back(Event{std::move(payload), received});
    ++count;
    return true;
  }
  Batch take() {
    Batch batch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      batch.events.swap(pending_.events);
      batch.lidar = std::exchange(pending_.lidar, 0);
      batch.imu = std::exchange(pending_.imu, 0);
      batch.fault = pending_.fault;
    }
    return batch;
  }
  void fail() {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.fault = true;
  }
  bool faulted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pending_.fault;
  }
private:
  const std::size_t lidar_limit_, imu_limit_;
  mutable std::mutex mutex_;
  Batch pending_;
};

// Only for non-authoritative preview data. One pending snapshot plus the
// consumer's in-flight snapshot. Destruction of replaced data is outside lock.
template<class Payload>
class LatestPreview {
public:
  bool put(Payload value) {
    std::optional<Payload> old;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      old.swap(pending_);
      pending_.emplace(std::move(value));
    }
    return old.has_value();
  }
  std::optional<Payload> take() {
    std::optional<Payload> value;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      value.swap(pending_);
    }
    return value;
  }
private:
  std::mutex mutex_;
  std::optional<Payload> pending_;
};
}  // namespace fast_lio_scheduler
