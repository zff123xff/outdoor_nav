#pragma once

// Diagnostic-only temporal 3D occupancy changes. No dependency on the estimator,
// ROS, PCL or ikd-Tree. A change is not a semantic object classification.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace voxel_ray_evidence {
using Clock = std::chrono::steady_clock;
using Vec3 = std::array<double, 3>;
struct Config {
  double voxel_size = 0.30;
  double ray_max_length = 15.0;
  double ray_start_margin = 0.50;
  double ray_endpoint_margin = 0.45;
  double window_s = 5.0;
  double candidate_max_age_s = 1.0;
  int min_hit_frames = 3;
  int min_free_frames = 5;
  int max_rays = 600;
  int max_input_points = 60000;
  int max_frame_voxels = 40000;
  int max_tracked_voxels = 120000;
  int max_markers = 3000;
  double soft_budget_ms = 30.0;
  void validate() const {
    auto positive = [](double x) { return std::isfinite(x) && x > 0.; };
    if (!positive(voxel_size) || voxel_size < .05 || voxel_size > 2. ||
        !positive(ray_max_length) || ray_max_length > 100. ||
        !std::isfinite(ray_start_margin) || ray_start_margin < 0. ||
        !positive(ray_endpoint_margin) || ray_start_margin + ray_endpoint_margin >= ray_max_length ||
        !positive(window_s) || window_s > 60. || !positive(candidate_max_age_s) ||
        candidate_max_age_s > window_s || min_hit_frames < 1 || min_free_frames < 1 ||
        min_hit_frames > 32 || min_free_frames > 32 || min_hit_frames + min_free_frames > 64 ||
        max_rays < 1 || max_rays > 10000 || max_input_points < 1 || max_input_points > 500000 ||
        max_frame_voxels < 1 || max_frame_voxels > 500000 ||
        max_tracked_voxels < max_frame_voxels || max_tracked_voxels > 1000000 ||
        max_markers < 1 || max_markers > 20000 || !positive(soft_budget_ms) || soft_budget_ms > 1000.)
      throw std::invalid_argument("invalid dynamic_voxel diagnostic configuration");
  }
};
struct Key {
  int32_t x, y, z;
  bool operator==(const Key &b) const { return x == b.x && y == b.y && z == b.z; }
};
struct Hash {
  size_t operator()(const Key &k) const noexcept {
    uint64_t h = static_cast<uint32_t>(k.x) * UINT64_C(0x9e3779b185ebca87);
    h ^= static_cast<uint32_t>(k.y) * UINT64_C(0xc2b2ae3d27d4eb4f);
    h ^= static_cast<uint32_t>(k.z) * UINT64_C(0x165667b19e3779f9);
    h ^= h >> 33; return static_cast<size_t>(h);
  }
};
inline bool finite(const Vec3 &p) {
  return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
}
inline bool key_of(const Vec3 &p, double leaf, Key &k) {
  if (!finite(p)) return false;
  int32_t a[3];
  for (int i = 0; i < 3; ++i) {
    const double v = std::floor(p[i] / leaf);
    // Leave headroom for the DDA neighbor step.
    if (v <= -1000000000. || v >= 1000000000.) return false;
    a[i] = static_cast<int32_t>(v);
  }
  k = {a[0], a[1], a[2]}; return true;
}
inline Vec3 center(const Key &k, double leaf) {
  return {{(k.x + .5)*leaf, (k.y + .5)*leaf, (k.z + .5)*leaf}};
}
inline double range(const Vec3 &a, const Vec3 &b) {
  return std::hypot(std::hypot(a[0]-b[0], a[1]-b[1]), a[2]-b[2]);
}
// 3D DDA. Report only cells with a positive-length interior traversal along
// the clipped ray. Do not turn zero-length corner/edge touches into free votes.
// Exclude rays exactly on a voxel boundary for a stationary axis: ambiguous.
// Callback false aborts the traversal (budget or capacity reached).
template<class Visitor>
bool trace_ray(const Vec3 &origin, const Vec3 &endpoint, const Config &c, Visitor visit) {
  const double len = range(origin, endpoint);
  if (!std::isfinite(len) || len > c.ray_max_length ||
      len <= c.ray_start_margin + c.ray_endpoint_margin) return true;
  Vec3 u{}, a{};
  for (int i = 0; i < 3; ++i) {
    u[i] = (endpoint[i]-origin[i])/len;
    a[i] = origin[i] + c.ray_start_margin*u[i];
    if (std::abs(u[i]) < 1e-14 && std::abs(a[i]/c.voxel_size - std::round(a[i]/c.voxel_size)) < 1e-9)
      return true;
  }
  Key k{};
  if (!key_of(a, c.voxel_size, k)) return true;
  int32_t cell[3] = {k.x,k.y,k.z};
  int step[3]{};
  double next[3], delta[3];
  for (int i = 0; i < 3; ++i) {
    if (std::abs(u[i]) < 1e-14) { next[i]=delta[i]=std::numeric_limits<double>::infinity(); continue; }
    step[i] = u[i] > 0. ? 1 : -1;
    const double face = (static_cast<double>(cell[i])+(step[i]>0 ? 1. : 0.))*c.voxel_size;
    next[i] = std::max(0.,(face-a[i])/u[i]); delta[i]=c.voxel_size/std::abs(u[i]);
  }
  const double stop = len-c.ray_start_margin-c.ray_endpoint_margin;
  const size_t max_steps = static_cast<size_t>(std::ceil(3.*stop/c.voxel_size))+8;
  double enter=0.;
  Key end_key{};
  const bool have_end_key=key_of(endpoint,c.voxel_size,end_key);
  for (size_t n=0; n<max_steps; ++n) {
    const double cross = std::min({next[0],next[1],next[2]});
    const double leave = std::min(cross, stop);
    // Do not vote free for the voxel containing the actual return, even
    // when the endpoint margin is smaller than the voxel diagonal.
    if (leave-enter > 1e-9 &&
        (!have_end_key || !(Key{cell[0],cell[1],cell[2]}==end_key)) &&
        !visit(Key{cell[0],cell[1],cell[2]})) return false;
    if (cross >= stop) return true;
    for (int i=0;i<3;++i) if (next[i] <= cross+1e-9) { cell[i]+=step[i]; next[i]+=delta[i]; }
    enter=cross;
  }
  return false; // unexpected numerical traversal limit: discard whole sample
}

enum class Change { Disappeared, Appeared };
struct Candidate {
  Key key;
  Change change;
  int hits;
  int frees;
  // True only if the current accepted frame supplies evidence for this change:
  // free for Disappeared, hit for Appeared. Historical candidates may be false.
  bool observed_this_frame = false;
};
struct Result {
  const char *status = "not_processed";
  size_t hit_voxels=0, free_voxels=0, rays=0, tracked=0;
  size_t disappeared=0, appeared=0;
  std::vector<Candidate> candidates;
};

class Filter {
  struct Evidence { uint64_t hit=0, free=0, seq=0; int64_t last_ns=0; };
  Config cfg_;
  std::unordered_map<Key,Evidence,Hash> evidence_;
  std::array<int64_t,64> stamps_{};
  uint64_t seq_=0;
  int64_t last_ns_=0;
  static uint64_t shift(uint64_t x,uint64_t n) { return n>=64 ? 0 : x<<n; }
  static int count(uint64_t x) { int n=0; while(x){x&=x-1; ++n;} return n; }
  static int first(uint64_t x) { if (!x) return 64; int n=0; while(!(x&1)){++n;x>>=1;} return n; }
  static uint64_t younger_than(int bit) { return bit>=64 ? ~uint64_t(0) : (uint64_t(1)<<bit)-1; }
 public:
  explicit Filter(const Config &c=Config{}) : cfg_(c) { cfg_.validate(); }
  const Config &config() const { return cfg_; }
  void clear() { evidence_.clear(); stamps_.fill(0); seq_=0; last_ns_=0; }
  // Endpoints must be real deskewed return points, not interpolated/centroid points.
  // The supplied origin is the end-of-scan lidar position (an approximation).
  Result update(const Vec3 &origin, const std::vector<Vec3> &points, int64_t stamp_ns,
                Clock::time_point begin=Clock::now()) {
    Result out;
    auto expired=[&]{return std::chrono::duration<double,std::milli>(Clock::now()-begin).count() >= cfg_.soft_budget_ms;};
    auto fail=[&](const char *s){out.status=s;out.tracked=evidence_.size();return out;};
    if (!finite(origin)||stamp_ns<=0||points.empty()||points.size()>static_cast<size_t>(cfg_.max_input_points)) return fail("invalid_or_oversized_input");
    if (last_ns_ && stamp_ns<=last_ns_) return fail("nonmonotonic_stamp");
    const int64_t window=static_cast<int64_t>(cfg_.window_s*1e9);
    const int64_t fresh=static_cast<int64_t>(cfg_.candidate_max_age_s*1e9);
    // 1=free, 2=hit. Build ALL endpoint guards before any ray tracing.
    std::unordered_map<Key,uint8_t,Hash> frame;
    std::vector<size_t> eligible;
    eligible.reserve(points.size());
    for(size_t i=0;i<points.size();++i) {
      if ((i&255)==0 && expired()) return fail("soft_budget_hit_collection");
      const auto &p=points[i]; Key k{};
      const double d=range(origin,p);
      if (!std::isfinite(d)||d<cfg_.ray_start_margin||d>cfg_.ray_max_length||!key_of(p,cfg_.voxel_size,k)) continue;
      frame[k]=2; eligible.push_back(i);
      if (frame.size()>static_cast<size_t>(cfg_.max_frame_voxels)) return fail("frame_voxel_cap");
    }
    out.hit_voxels=frame.size();
    if(eligible.empty()) return fail("no_eligible_returns");
    const size_t nr=std::min(eligible.size(),static_cast<size_t>(cfg_.max_rays));
    // Deterministic stratified sample with rotating offset. All eligible returns
    // still contribute hit guards; only the free-ray subset is sampled.
    for(size_t j=0;j<nr;++j) {
      if(expired()) return fail("soft_budget_raycast");
      const size_t lo=j*eligible.size()/nr, hi=(j+1)*eligible.size()/nr;
      const auto &p=points[eligible[lo+seq_%(hi-lo)]];
      if(!trace_ray(origin,p,cfg_,[&](const Key &k){
        const auto ins=frame.emplace(k,1); // existing hit always wins
        if(ins.second) ++out.free_voxels;
        return frame.size()<=static_cast<size_t>(cfg_.max_frame_voxels) && !expired();
      })) return fail("ray_budget_or_frame_cap");
      ++out.rays;
    }
    // Expiring stale history is safe even if the incoming sample is dropped.
    size_t visited=0;
    for(auto it=evidence_.begin();it!=evidence_.end();) {
      if((visited++&255)==0 && expired()) return fail("soft_budget_expiry");
      if(stamp_ns-it->second.last_ns>window || seq_-it->second.seq>=63) it=evidence_.erase(it);
      else ++it;
    }
    size_t added=0;
    for(const auto &v:frame) {
      if((visited++&255)==0 && expired()) return fail("soft_budget_capacity");
      if(evidence_.find(v.first)==evidence_.end()) ++added;
    }
    if(evidence_.size()+added>static_cast<size_t>(cfg_.max_tracked_voxels)) return fail("tracked_voxel_cap");
    if(expired()) return fail("soft_budget_before_commit");
    // No partial sample on a collection/cap failure. This bounded commit and
    // candidate scan may exceed the soft wall-time budget; they are not hard RT.
    ++seq_; last_ns_=stamp_ns; stamps_[seq_%64]=stamp_ns;
    uint64_t valid=0;
    for(uint64_t age=0;age<64 && age<seq_;++age) {
      const int64_t ts=stamps_[(seq_-age)%64];
      if(ts>0 && stamp_ns-ts<=window) valid|=uint64_t(1)<<age;
    }
    for(const auto &v:frame) {
      auto &e=evidence_[v.first];
      e.hit=shift(e.hit,seq_-e.seq)&valid;
      e.free=shift(e.free,seq_-e.seq)&valid;
      if(v.second==2) e.hit|=1; else e.free|=1;
      e.seq=seq_;e.last_ns=stamp_ns;
    }
    for(const auto &v:evidence_) {
      const auto &e=v.second;
      if(stamp_ns-e.last_ns>fresh) continue;
      const auto h=shift(e.hit,seq_-e.seq)&valid, f=shift(e.free,seq_-e.seq)&valid;
      if(!h||!f) continue;
      const int ih=first(h), iff=first(f), nh=count(h), nf=count(f);
      Change change;
      if(iff<ih && nh>=cfg_.min_hit_frames && count(f&younger_than(ih))>=cfg_.min_free_frames) {
        change=Change::Disappeared; ++out.disappeared;
      } else if(ih<iff && nf>=cfg_.min_free_frames && count(h&younger_than(iff))>=cfg_.min_hit_frames) {
        change=Change::Appeared; ++out.appeared;
      } else continue;
      if(out.candidates.size()<static_cast<size_t>(cfg_.max_markers)) {
        // h/f are aligned to seq_; bit 0 represents this accepted frame.
        const bool observed_this_frame =
            ((change == Change::Disappeared ? f : h) & uint64_t(1)) != 0;
        out.candidates.push_back({v.first,change,nh,nf,observed_this_frame});
      }
    }
    out.tracked=evidence_.size();out.status="ok";return out;
  }
};
} // namespace voxel_ray_evidence