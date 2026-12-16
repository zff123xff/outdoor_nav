// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <utility>

namespace teb_local_planner
{
// Single pending batch. No caller performs publication or waits for a
// consumer to finish. The replaced batch is destroyed outside the lock.
template<class Batch>
class LatestVisualBatch
{
public:
  void open()
  {
    std::optional<Batch> old;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      old.swap(pending_);
      open_ = true;
      replaced_ = 0;
    }
  }
  bool submit(Batch batch)
  {
    std::optional<Batch> old;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!open_) return false;
      old.swap(pending_);
      pending_.emplace(std::move(batch));
      if (old) ++replaced_;
    }
    cv_.notify_one();
    return true;
  }
  // A closed queue may drain its final batch, then returns false.
  bool waitTake(Batch &out, std::size_t &replaced)
  {
    std::optional<Batch> next;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [&]{return pending_.has_value() || !open_;});
      if (!pending_) return false;
      next.swap(pending_);
      replaced = replaced_;
    }
    out = std::move(*next);
    return true;
  }
  void close(bool drain)
  {
    std::optional<Batch> old;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      open_ = false;
      if (!drain) old.swap(pending_);
    }
    cv_.notify_all();
  }
private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Batch> pending_;
  std::size_t replaced_{0};
  bool open_{false};
};
}  // namespace teb_local_planner
