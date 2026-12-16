// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
// Identical package-local copies: no new inter-package dependencies.
#pragma once
#include <rclcpp/rclcpp.hpp>
#include "async_diagnostic.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <ctime>
#include <sys/syscall.h>
#include <unistd.h>
namespace nav_stage_probe {
using Clock = std::chrono::steady_clock;
struct Stamp {Clock::time_point wall; double cpu;};
inline Stamp sample() noexcept {
  const auto wall=Clock::now();
  timespec ts{};
  const double cpu=::clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts)==0
    ? double(ts.tv_sec)*1000.+double(ts.tv_nsec)*1e-6 : -1.;
  return {wall,cpu};
}
inline double wall_ms(Stamp a,Stamp b) noexcept {
  return std::chrono::duration<double,std::milli>(b.wall-a.wall).count();
}
inline double cpu_ms(Stamp a,Stamp b) noexcept {
  return a.cpu>=0. && b.cpu>=a.cpu ? b.cpu-a.cpu : -1.;
}
struct Stage {const char *name=nullptr; double wall=0.,cpu=0.; unsigned calls=0;};
struct Frame {
  std::array<Stage,32> stages{};
  std::size_t used=0;
  double wall=0.,cpu=0.;
  int64_t sensor_ns=0,steady_end_ns=0;
  bool complete=false;
};
struct Window {
  Clock::time_point last{};
  Frame worst{};
  unsigned count=0,slow=0,cpu_count=0;
  double wall_sum=0.,cpu_sum=0.;
  std::array<double,512> recent{};
};
class Trace {
public:
  Trace(Window &w,const rclcpp::Logger &logger,const char *tag,double slow_ms)
    : window_(w),logger_(logger),tag_(tag),slow_ms_(slow_ms),start_(sample()),prev_(start_) {}
  Trace(const Trace&)=delete;
  Trace& operator=(const Trace&)=delete;
  void arm(int64_t sensor_ns=0) noexcept {armed_=true;frame_.sensor_ns=sensor_ns;}
  void complete() noexcept {frame_.complete=true;}
  void mark(const char *name) noexcept {add(name,sample());}
  ~Trace() noexcept {finish();}
  void finish() noexcept {
    if(finished_) return;
    finished_=true;
    try {
      const auto end=sample();
      add("tail",end);
      frame_.wall=wall_ms(start_,end);frame_.cpu=cpu_ms(start_,end);
      frame_.steady_end_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(end.wall.time_since_epoch()).count();
      if(!armed_ && frame_.wall<slow_ms_) return;
      auto &w=window_;
      w.recent[w.count%w.recent.size()]=frame_.wall;
      ++w.count;w.wall_sum+=frame_.wall;
      if(frame_.cpu>=0.) {w.cpu_sum+=frame_.cpu;++w.cpu_count;}
      if(frame_.wall>=slow_ms_) ++w.slow;
      if(w.count==1 || frame_.wall>w.worst.wall) w.worst=frame_;
      if(w.last==Clock::time_point{}) w.last=end.wall;
      const auto age=end.wall-w.last;
      if(age<std::chrono::seconds(5) && !(w.slow && age>=std::chrono::seconds(1))) return;
      const auto n_samples=std::min(static_cast<std::size_t>(w.count),w.recent.size());
      auto rank=w.recent.begin()+(95*n_samples-1)/100;
      std::nth_element(w.recent.begin(),rank,w.recent.begin()+n_samples);
      char buf[3072];std::size_t used=0;
      auto append=[&](const char *fmt,auto... args) {
        if(used>=sizeof(buf)-1) return;
        const int n=std::snprintf(buf+used,sizeof(buf)-used,fmt,args...);
        if(n>0) used+=std::min(static_cast<std::size_t>(n),sizeof(buf)-used-1);
      };
      const auto &p=w.worst;
      append("[%s] tid=%ld n=%u slow=%u mean_wall_ms=%.2f mean_thread_cpu_ms=%.2f "
             "p95_wall_ms=%.2f p95_samples=%zu worst_wall_ms=%.2f worst_thread_cpu_ms=%.2f "
             "sensor_stamp_ns=%lld steady_end_ns=%lld complete=%d stages_wall_cpu_ms=",
             tag_,static_cast<long>(::syscall(SYS_gettid)),w.count,w.slow,
             w.wall_sum/w.count,w.cpu_count?w.cpu_sum/w.cpu_count:-1.,
             *rank,n_samples,p.wall,p.cpu,static_cast<long long>(p.sensor_ns),
             static_cast<long long>(p.steady_end_ns),int(p.complete));
      for(std::size_t i=0;i<p.used;++i) {
        const auto &s=p.stages[i];
        append("%s%s:%.2f/%.2f(%u)",i?",":"",s.name,s.wall,s.cpu,s.calls);
      }
      w=Window{};w.last=end.wall;
      NAV_ASYNC_INFO(logger_,"%s",buf);
    } catch(...) {} // diagnostics must not mask the original failure
  }
private:
  void add(const char *name,Stamp end) noexcept {
    const auto wall=wall_ms(prev_,end),cpu=cpu_ms(prev_,end);
    prev_=end;std::size_t i=0;
    while(i<frame_.used && std::strcmp(frame_.stages[i].name,name)!=0) ++i;
    if(i==frame_.used) {
      if(i==frame_.stages.size()) return;
      frame_.stages[i].name=name;++frame_.used;
    }
    auto &s=frame_.stages[i];s.wall+=wall;
    s.cpu=(cpu<0. || s.cpu<0.)?-1.:s.cpu+cpu;++s.calls;
  }
  Window &window_;rclcpp::Logger logger_;const char *tag_;double slow_ms_;
  Stamp start_,prev_;Frame frame_{};bool armed_=false,finished_=false;
};
} // namespace nav_stage_probe
