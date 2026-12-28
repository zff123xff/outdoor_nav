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
enum class TargetSource { Prior, Working, Live }; // Live is display/test only, never an NDT target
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
  std::mutex mutex_;
  WorkingMap map_;
  EvidenceConfig cfg_;
  voxel_ray_evidence::Config ray_;
  std::unordered_map<Key,Evidence,voxel_ray_evidence::Hash> evidence_;
  // Bounded journal of *already applied* LIO edits. NDT can only copy
  // consistent older edits into the independent reference view; it cannot
  // change the live map or its write permission.
  struct Pending {std::optional<Point> point;int64_t stamp=0;};
  std::unordered_map<Key,Pending,voxel_ray_evidence::Hash> pending_;
  bool pending_capacity_limited_=false,reference_frozen_=false;
  int64_t last_=0;
  size_t added_=0,removed_=0,replaced_=0,untracked_edits_=0;
  uint64_t revision_=0,reference_revision_=0;
  void record(Key key,std::optional<Point> p,int64_t stamp){
    auto it=pending_.find(key);
    if(it!=pending_.end()){it->second={p,stamp};return;}
    if(pending_.size()>=cfg_.max_tentative_voxels){pending_capacity_limited_=true;++untracked_edits_;return;}
    pending_.emplace(key,Pending{p,stamp});
  }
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
  // Discard eligibility to update NDT, not the actual live map.
  void discard_tentative(){
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.clear();pending_capacity_limited_=false;reference_frozen_=false;
  }
  void freeze_tentative(){
    std::lock_guard<std::mutex> lock(mutex_);
    reference_frozen_=true;evidence_.clear();
  }
  // NDT validates an already-written LIO edit for its reference view only.
  // Deletions use their voxel center to test the same geometric consistency.
  template<class Project> size_t validate_reference(int64_t through,Project project){
    std::lock_guard<std::mutex> lock(mutex_);
    if(reference_frozen_)return 0;
    size_t n=0;
    for(const auto &v:pending_){
      if(v.second.stamp>=through)continue;
      const auto center=voxel_ray_evidence::center(v.first,map_.lattice().leaf());
      const Point p=v.second.point.value_or(Point{float(center[0]),float(center[1]),float(center[2]),0.f});
      const auto corrected=project(p);Key k{};
      if(!corrected||!map_.lattice().key(corrected->xyz(),k)||!(k==v.first))continue;
      if(v.second.point)map_.reference_set(k,*v.second.point);
      else map_.reference_erase(k);
      ++n;
    }
    if(n)++reference_revision_;
    // Caller ends the validation epoch even if some edits were rejected.
    return n;
  }
  struct TentativePreview {
    std::vector<Point> points;size_t cells=0,confirmed=0,untracked=0;int64_t stamp=0;
    bool frozen=false,capacity_limited=false;
  };
  TentativePreview tentative_preview(size_t limit){
    std::lock_guard<std::mutex> lock(mutex_);
    TentativePreview out;out.cells=pending_.size();out.confirmed=pending_.size();
    out.untracked=untracked_edits_;out.stamp=last_;out.frozen=reference_frozen_;out.capacity_limited=pending_capacity_limited_;
    for(const auto &v:pending_)if(v.second.point&&out.points.size()<limit)out.points.push_back(*v.second.point);
    return out;
  }
  double leaf() const {return map_.lattice().leaf();}
  uint64_t revision(){std::lock_guard<std::mutex> lock(mutex_);return revision_;}
  uint64_t reference_revision(){std::lock_guard<std::mutex> lock(mutex_);return reference_revision_;}
  struct TargetSnapshot {std::vector<Point> points;uint64_t revision;};
  TargetSnapshot crop(const Vec3 &lo,const Vec3 &hi,TargetSource source){
    std::lock_guard<std::mutex> lock(mutex_);
    const bool prior_only=source==TargetSource::Prior;
    return {map_.crop(lo,hi,prior_only,source==TargetSource::Working),
        prior_only?0:source==TargetSource::Working?reference_revision_:revision_};
  }
  // Input endpoints and sensor origin are in the same map frame at scan stamp.
  // All accepted scans supply hit vetoes and free votes; only keyframes write
  // occupied geometry. A vote is per acquisition, never per ray.
  UpdateResult update(const Vec3 &origin,const std::vector<Point> &points,int64_t stamp,bool keyframe,Vec3 forward={1.,0.,0.},bool allow_existing_edits=true,double max_existing_range_m=100.){
    std::lock_guard<std::mutex> lock(mutex_);
    UpdateResult result;
    if(stamp<=last_||stamp<=0||!voxel_ray_evidence::finite(origin)||!std::isfinite(max_existing_range_m)||max_existing_range_m<0.||points.empty()||
       points.size()>cfg_.max_points||!voxel_ray_evidence::finite(forward)||std::hypot(forward[0],forward[1])<1e-6)return result;
    if(last_ && stamp-last_<int64_t(1e9/cfg_.rate_hz))return result;
    const auto &lattice=map_.lattice();
    std::unordered_map<Key,Point,voxel_ray_evidence::Hash> hits;
    std::unordered_set<Key,voxel_ray_evidence::Hash> frees;
    for(const auto &p:points){
      Key k{};if(!lattice.key(p.xyz(),k)||!std::isfinite(p.intensity)||
          voxel_ray_evidence::range(origin,p.xyz())>cfg_.range_m)continue;
      hits.try_emplace(k,p);
    }
    if(hits.empty()||hits.size()>cfg_.max_frame_voxels)return result;
    const size_t step=(points.size()-1)/cfg_.max_rays+1;
    if(allow_existing_edits)for(size_t i=0;i<points.size();i+=step){
      const auto &p=points[i];
      // Clear only real rays in the horizontal forward half-plane of base_link.
      if((p.x-origin[0])*forward[0]+(p.y-origin[1])*forward[1]<=0.||
         voxel_ray_evidence::range(origin,p.xyz())>max_existing_range_m)continue;
      bool occluded=false;
      if(!voxel_ray_evidence::trace_ray(origin,p.xyz(),ray_,[&](Key k){
        if(hits.count(k))occluded=true;
        if(occluded)return true;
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
    size_t new_evidence=0;
    for(const auto &v:hits)new_evidence+=!evidence_.count(v.first);
    for(const auto &k:frees)new_evidence+=!evidence_.count(k)&&!hits.count(k);
    if(evidence_.size()+new_evidence>cfg_.max_evidence){
      evidence_.clear();return result;
    }
    if(!allow_existing_edits)for(auto &v:evidence_)v.second.frees=0;
    for(const auto &v:hits){
      auto &e=evidence_[v.first];e.stamp=stamp;e.frees=0;e.hits=std::min(cfg_.min_hit,e.hits+1);
      if(keyframe){
        const bool existing=map_.contains(v.first);
        if(e.hits>=cfg_.min_hit&&(!existing||(allow_existing_edits&&
            voxel_ray_evidence::range(origin,v.second.xyz())<=max_existing_range_m))){
          map_.set(v.first,v.second);record(v.first,v.second,stamp);
          if(existing)++result.replaced;else ++result.added;
        }
      }
    }
    for(const auto &k:frees){
      auto &e=evidence_[k];e.stamp=stamp;e.hits=0;e.frees=std::min(cfg_.min_free,e.frees+1);
      if(e.frees>=cfg_.min_free){
        if(map_.contains(k)){map_.erase(k);record(k,std::nullopt,stamp);++result.removed;}
        evidence_.erase(k);
      }
    }
    last_=stamp;added_+=result.added;removed_+=result.removed;replaced_+=result.replaced;
    if(result.added||result.replaced||result.removed)++revision_;
    result.applied=true;result.tracked=evidence_.size();return result;
  }
  struct Preview {std::vector<Point> points;MapStats stats;size_t added=0,removed=0;int64_t stamp=0;uint64_t revision=0,reference_revision=0;size_t replaced=0;};
  std::optional<Preview> try_preview(size_t limit){
    std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);
    if(!lock.owns_lock())return std::nullopt;
    return Preview{map_.preview(limit),map_.stats(),added_,removed_,last_,revision_,reference_revision_,replaced_};
  }
  size_t export_pcd(const fs::path &path,bool reference=false){
    std::lock_guard<std::mutex> lock(mutex_);return map_.export_pcd(path,reference);
  }
};
}
