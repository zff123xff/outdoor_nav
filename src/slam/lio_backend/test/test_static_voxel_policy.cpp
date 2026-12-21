#include "static_voxel_policy.hpp"
#include "voxel_ray_evidence.hpp"
#include <stdexcept>
#include <unordered_set>
using namespace voxel_ray_evidence;
using static_voxel_policy::evaluate;
void check(bool b) { if (!b) throw std::runtime_error("static voxel policy regression"); }
int main() {
  check(!evaluate(true,0,0,0,3,5).clear_prior);
  check(!evaluate(true,0,0,4,3,5).clear_prior);
  check(evaluate(true,0,0,5,3,5).clear_prior);
  check(!evaluate(true,0,2,4,3,5).clear_prior);
  check(!evaluate(true,0,3,6,3,5).clear_prior);
  check(evaluate(true,0,3,7,3,5).clear_prior);
  // Historical hits in the same voxel or nearby occupied geometry must
  // not permanently protect old geometry that has strong free evidence.
  check(evaluate(true,0,0,10,3,5).clear_prior);
  check(evaluate(true,0,2,5,3,5).clear_prior);
  check(evaluate(true,0,2,100,3,5).clear_prior);
  // Adjacent wall has its own occupancy evidence: preserve it independently.
  check(!evaluate(true,1,8,0,3,5).clear_prior);
  check(!evaluate(true,1,8,16,3,5).clear_prior);
  check(evaluate(true,1,8,0,3,5).confirm_new);
  check(!evaluate(false,1,2,0,3,5).confirm_new);
  check(evaluate(false,1,3,1,3,5).confirm_new);
  check(!evaluate(false,1,3,2,3,5).confirm_new);
  check(!evaluate(false,0,100,0,3,5).confirm_new);
  Config cfg;
  cfg.voxel_size=.1; cfg.ray_start_margin=.05; cfg.ray_endpoint_margin=.15;
  cfg.ray_max_length=30.;
  const Vec3 sensor{.05,.05,.05}, behind{2.05,.05,.05}, obstacle{1.05,.05,.05};
  Key old{}, end{}; check(key_of(obstacle,cfg.voxel_size,old)); check(key_of(behind,cfg.voxel_size,end));
  std::size_t free_frames=0;
  for(int frame=0;frame<5;++frame) {
    std::unordered_set<Key,Hash> frees;
    for(int ray=0;ray<50;++ray) check(trace_ray(sensor,behind,cfg,[&](const Key &k){frees.insert(k);return true;}));
    check(!frees.count(end)); // endpoint never supplies free evidence
    free_frames+=frees.count(old); // multiple rays count as just one frame
  }
  check(free_frames==5 && evaluate(true,0,0,free_frames,3,5).clear_prior);
  std::unordered_set<Key,Hash> occluded;
  check(trace_ray(sensor,Vec3{.55,.05,.05},cfg,[&](const Key &k){occluded.insert(k);return true;}));
  check(!occluded.count(old)); // obstruction prevents evidence behind it
  std::unordered_set<Key,Hash> hits;
  hits.insert(old);
  check(!static_voxel_policy::free_vote(old,hits)); // same-frame hit veto
  check(static_voxel_policy::free_vote(end,hits));
  check(!evaluate(true,1,5,0,3,5).clear_prior);
}
