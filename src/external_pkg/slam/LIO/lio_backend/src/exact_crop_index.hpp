#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace lio_backend {
// Index an immutable registration cloud. Keep exactly the original CropBox
// membership and point order; do not widen the target or change NDT geometry.
template <typename Index>
class ExactCropIndex {
 public:
  template <typename Cloud>
  void reset(const Cloud &cloud) {
    ready_ = false;
    entries_.clear();
    if (cloud.size() > static_cast<std::size_t>(std::numeric_limits<Index>::max())) return;
    entries_.reserve(cloud.size());
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const auto &p = cloud[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        // Preserve PCL's existing handling of non-finite clouds via fallback.
        entries_.clear();
        return;
      }
      entries_.push_back({p.x, static_cast<Index>(i)});
    }
    std::sort(entries_.begin(), entries_.end(),
        [](const Entry &a, const Entry &b) { return a.x < b.x; });
    ready_ = true;
  }

  template <typename Cloud, typename Indices>
  bool query(const Cloud &cloud, float xmin, float xmax, float ymin, float ymax,
             float zmin, float zmax, Indices &out) const {
    if (!ready_ || entries_.size() != cloud.size() ||
        !std::isfinite(xmin) || !std::isfinite(xmax) ||
        !std::isfinite(ymin) || !std::isfinite(ymax) ||
        !std::isfinite(zmin) || !std::isfinite(zmax) ||
        xmin > xmax || ymin > ymax || zmin > zmax) return false;
    out.clear();
    const auto first = std::lower_bound(entries_.begin(), entries_.end(), xmin,
        [](const Entry &e, float x) { return e.x < x; });
    const auto last = std::upper_bound(first, entries_.end(), xmax,
        [](float x, const Entry &e) { return x < e.x; });
    for (auto it = first; it != last; ++it) {
      const auto &p = cloud[static_cast<std::size_t>(it->index)];
      if (p.y >= ymin && p.y <= ymax && p.z >= zmin && p.z <= zmax) {
        out.push_back(it->index);
      }
    }
    // CropBox returns input order; this also preserves existing cache equality.
    std::sort(out.begin(), out.end());
    return true;
  }

 private:
  struct Entry { float x; Index index; };
  std::vector<Entry> entries_;
  bool ready_ = false;
};
}  // namespace lio_backend
