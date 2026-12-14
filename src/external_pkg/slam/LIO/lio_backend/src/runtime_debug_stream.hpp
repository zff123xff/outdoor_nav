#pragma once
// Application diagnostics only. No runtime mutation of rcutils logger levels.
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <condition_variable>
#include <deque>
#include <thread>
#include <utility>
#include <mutex>
#include <string>

namespace lio_logging {
class DebugStream {
  rclcpp::Node &node_;
  std::atomic<bool> enabled_{false};
  rclcpp::Publisher<rcl_interfaces::msg::Log>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
  using Clock = std::chrono::steady_clock;
  std::mutex rate_mutex_;
  Clock::time_point window_{};
  unsigned count_ = 0;
  static constexpr unsigned max_per_second_ = 100;
  static constexpr size_t max_pending_ = 128;
  std::deque<rcl_interfaces::msg::Log> queue_;
  std::condition_variable cv_;
  bool stopping_ = false;
  std::thread worker_;
  void run() noexcept {
    for (;;) {
      rcl_interfaces::msg::Log msg;
      {
        std::unique_lock<std::mutex> lock(rate_mutex_);
        cv_.wait(lock,[this]{return stopping_ || !queue_.empty();});
        if (stopping_) return;
        msg = std::move(queue_.front()); queue_.pop_front();
      }
      if (enabled()) {
        try { publisher_->publish(msg); } catch (...) {}
      }
    }
  }
 public:
  explicit DebugStream(rclcpp::Node &node) : node_(node) {
    enabled_.store(node_.declare_parameter<bool>("debug_stream_on_start", false));
    // Compatible with existing reliable /rosout subscriptions. Volatile: no replay.
    publisher_ = node_.create_publisher<rcl_interfaces::msg::Log>(
        "/rosout", rclcpp::QoS(100).reliable().durability_volatile());
    service_ = node_.create_service<std_srvs::srv::SetBool>("~/set_debug_stream",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
               std_srvs::srv::SetBool::Response::SharedPtr response) {
          {
            std::lock_guard<std::mutex> lock(rate_mutex_);
            enabled_.store(request->data, std::memory_order_release);
            queue_.clear(); window_ = {}; count_ = 0;
          }
          response->success = true;
          response->message = request->data ? "application DEBUG enabled" : "application DEBUG disabled";
          RCLCPP_INFO(node_.get_logger(), "[DEBUG_STREAM] enabled=%s", request->data ? "true" : "false");
        });
    worker_ = std::thread([this]{ run(); });
  }
  ~DebugStream() {
    { std::lock_guard<std::mutex> lock(rate_mutex_); stopping_ = true; queue_.clear(); }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }
  bool enabled() const noexcept { return enabled_.load(std::memory_order_acquire); }
  template<class... Args>
  void emit(const char *file, const char *function, unsigned line,
            const char *format, Args... args) noexcept {
    if (!enabled()) return;
    try {
      // Bound optional diagnostic output, never wait for another diagnostic producer.
      std::unique_lock<std::mutex> lock(rate_mutex_, std::try_to_lock);
      if (!lock.owns_lock() || stopping_ || !enabled() || queue_.size() >= max_pending_) return;
      const auto now = Clock::now();
      if (now - window_ >= std::chrono::seconds(1)) { window_ = now; count_ = 0; }
      if (count_ >= max_per_second_) return;
      ++count_;
      char buffer[4096];
      const int n = std::snprintf(buffer, sizeof(buffer), format, args...);
      if (n < 0 || !enabled()) return;
      rcl_interfaces::msg::Log msg;
      msg.stamp = node_.now();
      msg.level = rcl_interfaces::msg::Log::DEBUG;
      msg.name = node_.get_logger().get_name();
      msg.msg = buffer;
      msg.file = file;
      msg.function = function;
      msg.line = line;
      queue_.push_back(std::move(msg));
      lock.unlock();
      cv_.notify_one();
    } catch (...) { /* Optional diagnostics must not break estimation. */ }
  }
};
}  // namespace lio_logging

// Keep conventional launch-level DEBUG working when the application stream is OFF.
// When ON, publish once to /rosout, bypassing only the logger severity filter.
#define LIO_DETAIL(stream, logger, ...) do { \
  auto *const lio_debug_stream_ptr = (stream); \
  if (lio_debug_stream_ptr && lio_debug_stream_ptr->enabled()) { \
    lio_debug_stream_ptr->emit(__FILE__, __func__, __LINE__, __VA_ARGS__); \
  } else { RCLCPP_DEBUG(logger, __VA_ARGS__); } \
} while (false)
