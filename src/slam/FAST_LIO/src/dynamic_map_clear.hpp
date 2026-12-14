#pragma once
// Optional consumer of backend disappearance candidates. No estimator state mutation.
#include <rclcpp/rclcpp.hpp>
#include "runtime_debug_stream.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>
#include <utility>

namespace fast_lio_dynamic_clear {
using Key=std::array<int32_t,3>;
using Vec=std::array<double,3>;
struct Hash { size_t operator()(const Key &k) const noexcept {
  return static_cast<size_t>(uint64_t(uint32_t(k[0]))*UINT64_C(0x9e3779b185ebca87)^uint64_t(uint32_t(k[1]))*UINT64_C(0xc2b2ae3d27d4eb4f)^uint64_t(uint32_t(k[2]))*UINT64_C(0x165667b19e3779f9));
}};
inline bool key_of(const Vec &p,double leaf,Key &k) {
  for(int i=0;i<3;++i) {double a=std::floor(p[i]/leaf);if(!std::isfinite(a)||std::abs(a)>1e8)return false;k[i]=static_cast<int32_t>(a);}return true;
}
inline Vec center(const Key &k,double leaf) {return {(k[0]+.5)*leaf,(k[1]+.5)*leaf,(k[2]+.5)*leaf};}
inline double distance(const Vec &a,const Vec &b) {return std::hypot(std::hypot(a[0]-b[0],a[1]-b[1]),a[2]-b[2]);}
inline int64_t ns(double s){return static_cast<int64_t>(s*1e9);}
inline int64_t stamp_ns(const builtin_interfaces::msg::Time &t){return int64_t(t.sec)*1000000000LL+t.nanosec;}

class Consumer {
  using Msg=sensor_msgs::msg::PointCloud2;
  using Clock=std::chrono::steady_clock;
  rclcpp::Node &node_;
  lio_logging::DebugStream *debug_stream_;
  Clock::time_point last_summary_{};
  size_t summary_plans_=0, summary_points_=0;
  double summary_ms_=0., summary_max_ms_=0.;
  std::string frame_;
  bool enabled_=false, dry_run_=true;
  double leaf_=.30, window_=5., max_age_=.5, max_gap_=.5, max_range_=10., budget_ms_=5., fraction_=.005;
  int min_free_=5, max_boxes_=8, max_points_=32, min_map_=500, min_matches_=50, max_candidates_=3000;
  rclcpp::Subscription<Msg>::SharedPtr sub_;
  std::mutex mailbox_mutex_;
  Msg::ConstSharedPtr pending_;
  // Only normal estimator callbacks access these fields.
  int64_t last_success_=0, ready_after_=0, consumed_stamp_=0;
  Clock::time_point last_success_wall_{};
  static bool native_big(){const uint16_t x=1;return *reinterpret_cast<const unsigned char*>(&x)==0;}
  static bool offset(const Msg &m,const char *name,size_t &out){
    for(const auto &f:m.fields) {
      if(f.name!=name)continue;
      if(f.datatype!=sensor_msgs::msg::PointField::FLOAT32||f.count!=1||uint64_t(f.offset)+4>m.point_step)return false;
      out=f.offset;return true;
    }
    return false;
  }
  static float read(const uint8_t *p,size_t off){float v;std::memcpy(&v,p+off,4);return v;}
  void receive(Msg::ConstSharedPtr m){
    if(!m)return;
    const auto n=uint64_t(m->width)*m->height;
    // Empty snapshots cancel old candidates. Never modify the tree in a callback.
    std::lock_guard<std::mutex> l(mailbox_mutex_);
    if(m->header.frame_id!=frame_||n>static_cast<uint64_t>(max_candidates_)||m->data.size()>1024*1024){pending_.reset();return;}
    if(!pending_||stamp_ns(m->header.stamp)>=stamp_ns(pending_->header.stamp)) pending_=std::move(m);
  }
 public:
  Consumer(rclcpp::Node &n,std::string frame,lio_logging::DebugStream *debug_stream=nullptr):node_(n),debug_stream_(debug_stream),frame_(std::move(frame)){
    auto d=[&](const char *k,double v){return n.declare_parameter<double>(std::string("dynamic_clear.")+k,v);};
    auto i=[&](const char *k,int v){return n.declare_parameter<int>(std::string("dynamic_clear.")+k,v);};
    enabled_=n.declare_parameter<bool>("dynamic_clear.enabled",false);
    dry_run_=n.declare_parameter<bool>("dynamic_clear.dry_run",true);
    auto topic=n.declare_parameter<std::string>("dynamic_clear.topic","dynamic_removed_voxels");
    leaf_=d("voxel_size",.30);window_=d("backend_evidence_window_s",5.);max_age_=d("max_candidate_age_s",.5);
    max_gap_=d("max_success_gap_s",.5);max_range_=d("max_range_m",10.);budget_ms_=d("soft_budget_ms",5.);fraction_=d("max_delete_fraction",.005);
    min_free_=i("min_free_frames",5);max_boxes_=i("max_voxels_per_update",8);max_points_=i("max_points_per_update",32);
    min_map_=i("min_map_points",500);min_matches_=i("min_effective_matches",50);max_candidates_=i("max_input_candidates",3000);
    if(!enabled_)return;
    auto within=[](double x,double lo,double hi){return std::isfinite(x)&&x>=lo&&x<=hi;};
    if(frame_.empty()||topic.empty()||!within(leaf_,.05,2.)||!within(window_,.1,60.)||!within(max_age_,.01,2.)||!within(max_gap_,.05,2.)||!within(max_range_,.1,50.)||!within(budget_ms_,.1,100.)||!within(fraction_,.0001,.02)||min_free_<1||min_free_>64||max_boxes_<1||max_boxes_>64||max_points_<1||max_points_>256||min_map_<100||min_matches_<5||max_candidates_<1||max_candidates_>10000)throw std::invalid_argument("invalid dynamic_clear parameters");
    sub_=n.create_subscription<Msg>(topic,rclcpp::QoS(1).reliable().durability_volatile(),[this](Msg::ConstSharedPtr m){receive(std::move(m));});
    RCLCPP_INFO(n.get_logger(),"[DYNAMIC_CLEAR] enabled=true dry_run=%s frame=%s leaf=%.3f",dry_run_?"true":"false",frame_.c_str(),leaf_);
  }
  bool enabled() const{return enabled_;}
  void invalidate(){if(!enabled_)return;last_success_=ready_after_=consumed_stamp_=0;last_success_wall_={};std::lock_guard<std::mutex> l(mailbox_mutex_);pending_.reset();}
  // Invoked ONLY after successful normal lidar posterior and original map_incremental.
  // transform: current dense deskewed lidar point -> odom. No extra tree traversal thread.
  template<class Tree,class Cloud,class Transform>
  void after_success(Tree &tree,const Cloud &scan,Transform transform,const Vec &origin,int64_t stamp,int matches){
    if(!enabled_)return;
    const auto begin=Clock::now();
    const auto overdue=[&]{return std::chrono::duration<double,std::milli>(Clock::now()-begin).count()>budget_ms_;};
    if(stamp<=0||!std::isfinite(origin[0])||!std::isfinite(origin[1])||!std::isfinite(origin[2])){invalidate();return;}
    if(!last_success_||stamp<=last_success_||stamp-last_success_>ns(max_gap_)||begin-last_success_wall_>std::chrono::duration<double>(max_gap_)){
      invalidate();ready_after_=stamp+ns(window_+max_age_);
    }
    last_success_=stamp;last_success_wall_=begin;
    Msg::ConstSharedPtr m;
    {std::lock_guard<std::mutex> l(mailbox_mutex_);if(pending_&&stamp_ns(pending_->header.stamp)<=stamp){m=std::move(pending_);pending_.reset();}}
    if(!m||stamp<ready_after_||matches<min_matches_)return;
    const auto t=stamp_ns(m->header.stamp);
    if(t<=consumed_stamp_||t<=0||t<ready_after_||stamp-t>ns(max_age_))return;
    consumed_stamp_=t;
    const int64_t now=node_.now().nanoseconds();if(now<=0||now-t>ns(max_age_)||t-now>ns(.1))return;
    const uint64_t count=uint64_t(m->width)*m->height;
    if(!count)return;
    size_t x,y,z,f,v,w,fc;
    if(m->header.frame_id!=frame_||m->height!=1||count>static_cast<uint64_t>(max_candidates_)||m->is_bigendian!=native_big()||!m->point_step||uint64_t(m->width)*m->point_step!=m->row_step||m->row_step!=m->data.size()||!offset(*m,"x",x)||!offset(*m,"y",y)||!offset(*m,"z",z)||!offset(*m,"intensity",f)||!offset(*m,"voxel_size",v)||!offset(*m,"evidence_window_s",w)||!offset(*m,"free_current",fc)){
      RCLCPP_WARN(node_.get_logger(),"[DYNAMIC_CLEAR_REJECT] missing/invalid candidate metadata; update backend header too");return;
    }
    struct Candidate{Key key;double range;};std::vector<Candidate> candidates;std::unordered_set<Key,Hash> dedup;
    for(size_t j=0;j<count;++j){const auto *p=m->data.data()+j*m->point_step;const float size=read(p,v),win=read(p,w),free=read(p,f);
      if(!std::isfinite(size)||std::abs(size-leaf_)>1e-6||!std::isfinite(win)||std::abs(win-window_)>1e-5){RCLCPP_WARN(node_.get_logger(),"[DYNAMIC_CLEAR_REJECT] backend voxel/window mismatch");return;}
      if(read(p,fc)!=1.f||!std::isfinite(free)||free<min_free_||free>64||std::floor(free)!=free)continue;
      Vec a{read(p,x),read(p,y),read(p,z)};Key k;if(!key_of(a,leaf_,k))continue;const auto c=center(k,leaf_);
      if(distance(a,c)>std::max(1e-5,leaf_*.005))continue;
      const double r=distance(c,origin);if(r<.5||r>max_range_||!dedup.insert(k).second)continue;candidates.push_back({k,r});
    }
    if(candidates.empty()||overdue()||scan.empty()||scan.size()>500000)return;
    std::sort(candidates.begin(),candidates.end(),[](const auto&a,const auto&b){return a.range<b.range;});
    std::unordered_set<Key,Hash> hit;hit.reserve(scan.size());
    for(const auto &p:scan){const auto q=transform(p);Key k;if(key_of(q,leaf_,k))hit.insert(k);if(overdue())return;}
    if(hit.empty())return;
    const int valid=tree.validnum();if(valid<=min_map_)return;
    const int cap=std::min({max_points_,valid-min_map_,static_cast<int>(std::floor(valid*fraction_))});if(cap<=0)return;
    typename Tree::PointVector selected;
    size_t boxes=0,veto=0,saturated=0;
    for(const auto &c:candidates){if(boxes>=static_cast<size_t>(max_boxes_)||selected.size()>=static_cast<size_t>(cap)||overdue())break;
      ++boxes;bool protected_hit=false;
      // Protect candidate and all 26 neighbor cells against current-frame returns.
      for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy)for(int dz=-1;dz<=1;++dz)if(hit.count(Key{c.key[0]+dx,c.key[1]+dy,c.key[2]+dz}))protected_hit=true;
      if(protected_hit){++veto;continue;}
      const auto a=center(c.key,leaf_);typename Tree::PointVector near;std::vector<float> distances;
      typename Tree::PointVector::value_type query{};query.x=a[0];query.y=a[1];query.z=a[2];
      const int remaining=cap-static_cast<int>(selected.size());const int k=std::min(257,remaining+1);
      tree.Nearest_Search(query,k,near,distances,static_cast<float>(std::sqrt(3.)*leaf_*.5+1e-5));
      // Saturated search cannot prove all voxel points fit the deletion budget.
      if(near.size()>=static_cast<size_t>(k)){++saturated;continue;}
      for(const auto &p:near){Key pk;if(key_of(Vec{p.x,p.y,p.z},leaf_,pk)&&pk==c.key)selected.push_back(p);}
    }
    if(overdue()||selected.empty()||selected.size()>static_cast<size_t>(cap))return;
    // No box deletion, no raw root access. Existing exact-point API bounds the number
    // of requested deletions. It may internally rebuild: budget is soft, not hard RT.
    const int64_t commit_now=node_.now().nanoseconds();
    if(commit_now<=0||commit_now<t||commit_now-t>ns(max_age_))return;
    if(!dry_run_)tree.Delete_Points(selected);
    const double detail_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    ++summary_plans_; summary_points_+=selected.size(); summary_ms_+=detail_ms; summary_max_ms_=std::max(summary_max_ms_,detail_ms);
    const auto report_now=Clock::now();
    if(last_summary_==Clock::time_point{}) last_summary_=report_now;
    if(report_now-last_summary_>=std::chrono::seconds(5)){
      RCLCPP_INFO(node_.get_logger(),"[DYNAMIC_CLEAR_PERF] mode=%s plans=%zu requested_points=%zu mean_ms=%.2f max_ms=%.2f",dry_run_?"DRY_RUN":"DELETE",summary_plans_,summary_points_,summary_ms_/summary_plans_,summary_max_ms_);
      last_summary_=report_now;summary_plans_=summary_points_=0;summary_ms_=summary_max_ms_=0.;
    }
    LIO_DETAIL(debug_stream_,node_.get_logger(),"[DYNAMIC_CLEAR] mode=%s stamp=%lld inspected=%zu hit_veto=%zu saturated=%zu requested_points=%zu map_before=%d elapsed_ms=%.2f",dry_run_?"DRY_RUN":"DELETE",static_cast<long long>(t),boxes,veto,saturated,selected.size(),valid,detail_ms);
  }
};
} // namespace fast_lio_dynamic_clear
