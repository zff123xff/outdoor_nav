#pragma once
#include "working_map.hpp"
#include "static_voxel_policy.hpp"
#include <mutex>
#include <atomic>
#include <unordered_set>

namespace incremental_map {
struct EvidenceConfig {
  double rate_hz=5.,range_m=15.,window_s=5.;
  int min_hit=3,min_free=5;
  size_t max_points=60000,max_rays=600,max_evidence=120000,max_frame_voxels=80000;
  size_t max_tentative_voxels=120000;
};
struct UpdateResult {
  bool applied=false;
  size_t added=0,replaced=0,removed=0,tracked=0;
};
// A single worker owns the NDT snapshot. A relocation always uses the immutable
// prior; tracking uses a copy of the merged map from before the current scan.
enum class TargetSource { Prior, Working };
inline TargetSource target_source(bool committed, bool candidate_pending, bool search_pending) {
  return !committed || candidate_pending || search_pending ? TargetSource::Prior : TargetSource::Working;
}
struct TargetSnapshotState {
  TargetSource source = TargetSource::Prior;
  uint64_t revision = 0, request_generation = 0;
  int64_t refreshed_ns = 0;
  bool valid = false;
  bool needs_refresh(TargetSource next, uint64_t map_revision, uint64_t generation,
                     bool moved, int64_t now_ns, int64_t period_ns) const {
    return !valid || source != next || request_generation != generation || moved ||
        (next == TargetSource::Working && revision != map_revision &&
         now_ns - refreshed_ns >= period_ns);
  }
};
class IncrementalMapper {
  struct Evidence {int hits=0,frees=0;int64_t stamp=0;};
  std::mutex mutex_,tentative_mutex_;
  WorkingMap map_;
  EvidenceConfig cfg_;
  voxel_ray_evidence::Config ray_;
  std::unordered_map<Key,Evidence,voxel_ray_evidence::Hash> evidence_;
  struct Tentative { Point point; int hits=0; int64_t first=0, stamp=0, confirmed=0; };
  std::unordered_map<Key,Tentative,voxel_ray_evidence::Hash> tentative_;
  int64_t last_tentative_=0;
  bool tentative_frozen_=false,tentative_capacity_limited_=false;
  std::atomic<int64_t> last_{0}; // committed acquisition watermark for the independent LIO worker
  size_t added_=0,removed_=0;
  uint64_t revision_=0; // one revision per applied geometry-changing acquisition
 public:
  IncrementalMapper(const fs::path &prior,const fs::path &root,MapConfig map_cfg,EvidenceConfig cfg):
    map_(prior,root,map_cfg),cfg_(cfg){
    if(!std::isfinite(cfg.rate_hz)||cfg.rate_hz<=0||cfg.rate_hz>20||
       !std::isfinite(cfg.range_m)||cfg.range_m<1||cfg.range_m>100||
       !std::isfinite(cfg.window_s)||cfg.window_s<=0||cfg.window_s>60||
       cfg.min_hit<1||cfg.min_hit>32||cfg.min_free<1||cfg.min_free>32||
       !cfg.max_points||cfg.max_points>500000||!cfg.max_rays||cfg.max_rays>10000||
       !cfg.max_frame_voxels||cfg.max_frame_voxels>500000||
       cfg.max_evidence<cfg.max_frame_voxels||cfg.max_evidence>1000000||
       !cfg.max_tentative_voxels||cfg.max_tentative_voxels>1000000)
      throw std::invalid_argument("invalid incremental evidence configuration");
    ray_.voxel_size=map_cfg.leaf;ray_.ray_max_length=cfg.range_m;
    ray_.ray_start_margin=.5;ray_.ray_endpoint_margin=1.5*map_cfg.leaf;
    if(ray_.ray_start_margin+ray_.ray_endpoint_margin>=ray_.ray_max_length)
      throw std::invalid_argument("incremental ray margins exceed range");
  }
  // Clear temporary evidence when pose alignment is lost or reset. Persisted
  // map changes are not retracted and historical scans are not kept.
  void reset_evidence(){std::lock_guard<std::mutex> lock(mutex_);evidence_.clear();}
  // The temporary layer is never read by crop(), preview() or export_pcd().
  // One hit per acquisition, no ray/free evidence and no cache writes.
  void discard_tentative() {
    std::lock_guard<std::mutex> lock(tentative_mutex_); tentative_.clear(); last_tentative_=0; tentative_frozen_=false; tentative_capacity_limited_=false;
  }
  // Hitting a safety bound stops all accumulation and promotion but retains
  // the bounded snapshot for operator inspection. Only a reset/new NDT
  // anchor may release this layer; it never becomes a registration target.
  void freeze_tentative() {
    std::lock_guard<std::mutex> lock(tentative_mutex_); tentative_frozen_=true;
  }
  bool stage(const Vec3 &origin,const std::vector<Point> &points,int64_t stamp) {
    // No WorkingMap/cache lock on the high-rate path: the lattice is immutable.
    std::lock_guard<std::mutex> lock(tentative_mutex_);
    if(tentative_frozen_||stamp<=last_tentative_||stamp<=last_||!voxel_ray_evidence::finite(origin)||
       points.empty()||points.size()>cfg_.max_points)return false;
    const auto &lattice=map_.lattice();
    const int64_t window=int64_t(cfg_.window_s*1e9);
    for(auto it=tentative_.begin();it!=tentative_.end();)
      if(it->second.hits<cfg_.min_hit&&stamp-it->second.first>window)it=tentative_.erase(it);else ++it;
    std::unordered_map<Key,Point,voxel_ray_evidence::Hash> hits;
    for(const auto &p:points){
      Key k{}; const double dx=p.x-origin[0],dy=p.y-origin[1],dz=p.z-origin[2];
      if(dx*dx+dy*dy+dz*dz>cfg_.range_m*cfg_.range_m||
         !lattice.key(p.xyz(),k)||!std::isfinite(p.intensity))continue;
      hits.try_emplace(k,p);
    }
    if(hits.empty()||hits.size()>cfg_.max_frame_voxels)return false;
    tentative_capacity_limited_=false;
    for(const auto &v:hits){
      auto it=tentative_.find(v.first);
      if(it==tentative_.end()){
        if(tentative_.size()>=cfg_.max_tentative_voxels){tentative_capacity_limited_=true;continue;}
        it=tentative_.emplace(v.first,Tentative{v.second,0,stamp,0,0}).first;
      }
      auto &e=it->second;e.stamp=stamp;
      if(e.hits<cfg_.min_hit){e.point=v.second;++e.hits;if(e.hits==cfg_.min_hit)e.confirmed=stamp;}
    }
    last_tentative_=stamp;
    return true;
  }
  // Only the NDT worker calls this AFTER an independent successful match.
  // The supplied transform checks/reprojects each candidate; no future
  // observation or existing voxel can be promoted. No free-space votes.
  template<class Project> size_t promote(int64_t through,Project project,bool validated_session=false){
    std::scoped_lock lock(mutex_,tentative_mutex_);
    if(tentative_frozen_)return 0;
    size_t n=0;
    for(const auto &v:tentative_){
      const auto &e=v.second;
      if(e.hits<cfg_.min_hit||e.confirmed>=through||
         (!validated_session&&through-e.first>int64_t(cfg_.window_s*1e9)))continue;
      const auto p=project(e.point);
      Key k{};
      if(!p||!map_.lattice().key(p->xyz(),k)||!(k==v.first)||map_.contains(k))continue;
      map_.set(k,*p);++n;
    }
    tentative_.clear();last_tentative_=0;tentative_capacity_limited_=false;
    if(n){added_+=n;++revision_;}
    return n;
  }
  struct TentativePreview {std::vector<Point> points;size_t cells=0,confirmed=0;int64_t stamp=0;bool frozen=false,capacity_limited=false;};
  TentativePreview tentative_preview(size_t limit){
    std::lock_guard<std::mutex> lock(tentative_mutex_);
    TentativePreview result;result.cells=tentative_.size();result.stamp=last_tentative_;result.frozen=tentative_frozen_;result.capacity_limited=tentative_capacity_limited_;
    for(const auto &v:tentative_){
      if(v.second.hits<cfg_.min_hit)continue;
      ++result.confirmed;
      if(result.points.size()<limit)result.points.push_back(v.second.point);
    }
    return result;
  }
  double leaf() const {return map_.lattice().leaf();}
  uint64_t revision(){
    std::lock_guard<std::mutex> lock(mutex_);return revision_;
  }
  struct TargetSnapshot {std::vector<Point> points;uint64_t revision;};
  TargetSnapshot crop(const Vec3 &lo,const Vec3 &hi,TargetSource source){
    std::lock_guard<std::mutex> lock(mutex_);
    const bool prior_only=source==TargetSource::Prior;
    return {map_.crop(lo,hi,prior_only),prior_only?0:revision_};
  }
  // Input endpoints and sensor origin are in the same map frame at scan stamp.
  // All accepted scans supply hit vetoes and free votes; only keyframes write
  // occupied geometry. A vote is per acquisition, never per ray.
  UpdateResult update(const Vec3 &origin,const std::vector<Point> &points,int64_t stamp,bool keyframe,Vec3 forward={1.,0.,0.}){
    std::lock_guard<std::mutex> lock(mutex_);
    UpdateResult result;
    if(stamp<=last_||stamp<=0||!voxel_ray_evidence::finite(origin)||points.empty()||
       points.size()>cfg_.max_points||!voxel_ray_evidence::finite(forward)||std::hypot(forward[0],forward[1])<1e-6)return result;
    if(last_ && stamp-last_<int64_t(1e9/cfg_.rate_hz))return result;
    const auto &lattice=map_.lattice();
    std::unordered_map<Key,Point,voxel_ray_evidence::Hash> hits;
    std::unordered_set<Key,voxel_ray_evidence::Hash> frees;
    for(const auto &p:points){
      Key k{};if(!lattice.key(p.xyz(),k)||!std::isfinite(p.intensity))continue;
      hits.try_emplace(k,p);
    }
    if(hits.empty()||hits.size()>cfg_.max_frame_voxels)return result;
    const size_t step=(points.size()-1)/cfg_.max_rays+1;
    for(size_t i=0;i<points.size();i+=step){
      const auto &p=points[i];
      // Clear only real rays in the horizontal forward half-plane of base_link.
      if((p.x-origin[0])*forward[0]+(p.y-origin[1])*forward[1]<=0.)continue;
      if(!voxel_ray_evidence::trace_ray(origin,p.xyz(),ray_,[&](Key k){
        if(static_voxel_policy::free_vote(k,hits) &&
           (evidence_.count(k)||map_.contains(k)))frees.insert(k);
        return frees.size()+hits.size()<=cfg_.max_frame_voxels;
      }))return result; // no partial acquisition votes
    }
    const int64_t window=int64_t(cfg_.window_s*1e9);
    for(auto it=evidence_.begin();it!=evidence_.end();)
      if(stamp-it->second.stamp>window)it=evidence_.erase(it);else ++it;
    // Conservative upper bound: drop this entire frame if its evidence would
    // exceed the cap. Clearing evidence never erases map geometry.
    if(evidence_.size()+hits.size()+frees.size()>cfg_.max_evidence){
      evidence_.clear();return result;
    }
    for(const auto &v:hits){
      auto &e=evidence_[v.first];e.stamp=stamp;e.frees=0;e.hits=std::min(cfg_.min_hit,e.hits+1);
      if(keyframe){
        const bool existing=map_.contains(v.first);
        if(existing||e.hits>=cfg_.min_hit){
          map_.set(v.first,v.second);
          if(existing)++result.replaced;else ++result.added;
        }
      }
    }
    for(const auto &k:frees){
      auto &e=evidence_[k];e.stamp=stamp;e.hits=0;e.frees=std::min(cfg_.min_free,e.frees+1);
      if(e.frees>=cfg_.min_free){
        if(map_.contains(k)){map_.erase(k);++result.removed;}
        evidence_.erase(k);
      }
    }
    last_=stamp;added_+=result.added;removed_+=result.removed;
    if(result.added||result.replaced||result.removed)++revision_;
    result.applied=true;result.tracked=evidence_.size();return result;
  }
  struct Preview {std::vector<Point> points;MapStats stats;size_t added=0,removed=0;int64_t stamp=0;uint64_t revision=0;};
  std::optional<Preview> try_preview(size_t limit){
    std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);
    if(!lock.owns_lock())return std::nullopt;
    return Preview{map_.preview(limit),map_.stats(),added_,removed_,last_,revision_};
  }
  size_t export_pcd(const fs::path &path){
    std::lock_guard<std::mutex> lock(mutex_);return map_.export_pcd(path);
  }
};
}
