#pragma once
#include <cstddef>

// Shared static-map evidence decision used by the live replay and final save.
// Unobserved is never free. Counts are distinct keyframes, not individual rays.
namespace static_voxel_policy {
inline bool strong_free(std::size_t hits, std::size_t frees, std::size_t min_free) {
  return frees >= min_free && frees > hits && frees - hits > hits;
}
template<class Key, class HitSet>
bool free_vote(const Key &key, const HitSet &hits) { return hits.find(key) == hits.end(); }
// Neighbor observations are useful for diagnostics but cannot veto a voxel's own free evidence.
struct Decision { bool clear_prior; bool confirm_new; };
inline Decision evaluate(bool old, std::size_t new_points, std::size_t hits,
                         std::size_t frees,
                         std::size_t min_hit, std::size_t min_free) {
  return {old && strong_free(hits, frees, min_free),
          new_points > 0 && hits >= min_hit && hits >= frees && hits - frees >= frees};
}
} // namespace static_voxel_policy
