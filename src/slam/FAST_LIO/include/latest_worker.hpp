#pragma once
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

// One pending item plus one in-flight item. Only lifecycle owner starts/stops.
// Never hold the mailbox lock while running user work or destroying replaced data.
namespace nav_async {
template<class T>
class LatestWorker {
public:
  enum class Offer {accepted,replaced,closed};
  LatestWorker()=default;
  LatestWorker(const LatestWorker&)=delete;
  LatestWorker& operator=(const LatestWorker&)=delete;
  ~LatestWorker(){stop();}
  template<class Fn> void start(Fn fn) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(thread_.joinable()) return;
    stopping_=false;
    try {
      thread_=std::thread([this,fn=std::move(fn)]() mutable {
        for(;;) {
          std::optional<T> work;
          {
            std::unique_lock<std::mutex> l(mutex_);
            cv_.wait(l,[this]{return stopping_ || pending_.has_value();});
            if(stopping_) return;
            work.swap(pending_);
          }
          try {fn(std::move(*work));} catch(...) {++errors_;}
        }
      });
    } catch(...) {stopping_=true;throw;}
  }
  Offer offer(T value) {
    std::optional<T> old;
    {
      std::lock_guard<std::mutex> l(mutex_);
      if(stopping_) return Offer::closed;
      old.swap(pending_);
      pending_.emplace(std::move(value));
    }
    cv_.notify_one();
    return old?Offer::replaced:Offer::accepted;
  }
  void clear() {
    std::optional<T> old;
    {std::lock_guard<std::mutex> l(mutex_);old.swap(pending_);}
  }
  void stop() {
    std::optional<T> old;
    {std::lock_guard<std::mutex> l(mutex_);stopping_=true;old.swap(pending_);}
    cv_.notify_all();
    if(thread_.joinable()) thread_.join();
  }
  std::size_t errors() const noexcept{return errors_.load();}
private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<T> pending_;
  bool stopping_=true;
  std::thread thread_;
  std::atomic<std::size_t> errors_{0};
};
}
