#pragma once
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>

// Bounded, best-effort diagnostics only. No ROS logging call or DDS publication
// on the producer thread. Never use this channel for control or fault state.
namespace nav_async {
class Diagnostics {
  using Steady=std::chrono::steady_clock;
  struct Item {
    char logger[256]{};
    char message[4096]{};
    long long steady_ns=0, system_ns=0;
    bool warning=false;
  };
  static constexpr std::size_t capacity=128;
  std::array<Item,capacity> queue_{};
  std::size_t head_=0,size_=0;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<unsigned long long> dropped_{0};
  bool stopping_=false;
  std::thread worker_;
  void run() noexcept {
    for(;;) {
      Item item;
      {
        std::unique_lock<std::mutex> l(mutex_);
        cv_.wait(l,[this]{return stopping_||size_!=0;});
        if(stopping_) return;
        item=queue_[head_];
        head_=(head_+1)%capacity;--size_;
      }
      try {
        auto logger=rclcpp::get_logger(item.logger);
        const auto lost=dropped_.exchange(0);
        if(lost) {
          RCLCPP_WARN(logger,"[ASYNC_DIAGNOSTIC_DROPPED] count=%llu",lost);
        }
        if(item.warning) {
          RCLCPP_WARN(logger,"%s event_steady_ns=%lld event_system_ns=%lld",
            item.message,item.steady_ns,item.system_ns);
        } else {
          RCLCPP_INFO(logger,"%s event_steady_ns=%lld event_system_ns=%lld",
            item.message,item.steady_ns,item.system_ns);
        }
      } catch(...) {} // diagnostic transport has no authority
    }
  }
  Diagnostics():worker_([this]{run();}){}
public:
  static Diagnostics &instance(){static Diagnostics d;return d;}
  ~Diagnostics() {
    {std::lock_guard<std::mutex> l(mutex_);stopping_=true;size_=0;}
    cv_.notify_all();if(worker_.joinable())worker_.join();
  }
  Diagnostics(const Diagnostics&)=delete;
  Diagnostics& operator=(const Diagnostics&)=delete;
  template<class... Args>
  void emit(bool warning,const rclcpp::Logger &logger,const char *fmt,Args... args) noexcept {
    try {
      Item item;
      item.steady_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
      item.system_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
      item.warning=warning;
      std::snprintf(item.logger,sizeof(item.logger),"%s",logger.get_name());
      if(std::snprintf(item.message,sizeof(item.message),fmt,args...)<0)return;
      {
        std::unique_lock<std::mutex> l(mutex_,std::try_to_lock);
        // Reserve 32 slots for warnings; drop rather than block a producer.
        if(!l.owns_lock() || stopping_ || size_>=capacity || (!warning&&size_>=96)) {
          ++dropped_;return;
        }
        queue_[(head_+size_)%capacity]=item;++size_;
      }
      cv_.notify_one();
    }catch(...){++dropped_;}
  }
};
inline bool diagnostic_due(std::chrono::steady_clock::time_point &last,long long ms) noexcept {
  const auto now=std::chrono::steady_clock::now();
  if(last!=std::chrono::steady_clock::time_point{} && now-last<std::chrono::milliseconds(ms))return false;
  last=now;return true;
}
}
#define NAV_ASYNC_INFO(logger, ...) do { \
  ::nav_async::Diagnostics::instance().emit(false,logger,__VA_ARGS__); \
} while(false)
#define NAV_ASYNC_WARN(logger, ...) do { \
  ::nav_async::Diagnostics::instance().emit(true,logger,__VA_ARGS__); \
} while(false)
#define NAV_ASYNC_INFO_THROTTLE(logger, clock, ms, ...) do { \
  static thread_local std::chrono::steady_clock::time_point nav_async_last{}; \
  if(::nav_async::diagnostic_due(nav_async_last,ms)) {NAV_ASYNC_INFO(logger,__VA_ARGS__);} \
} while(false)
#define NAV_ASYNC_WARN_THROTTLE(logger, clock, ms, ...) do { \
  static thread_local std::chrono::steady_clock::time_point nav_async_last{}; \
  if(::nav_async::diagnostic_due(nav_async_last,ms)) {NAV_ASYNC_WARN(logger,__VA_ARGS__);} \
} while(false)
