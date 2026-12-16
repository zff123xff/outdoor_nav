// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <array>
#include <cmath>
#include <cstddef>

namespace teb_local_planner
{
// Bounded collision feedback, owned by the serial control path. Store world
// coordinates, never rolling grid indices. No independent occupancy or TTL.
class CollisionFeedback
{
public:
  struct Cell {double x{0.}, y{0.};};
  static constexpr std::size_t capacity = 64;
  static bool same(Cell a, Cell b) noexcept
  {return std::abs(a.x-b.x) <= 1e-6 && std::abs(a.y-b.y) <= 1e-6;}
  void clear() noexcept {size_=0;}
  std::size_t size() const noexcept {return size_;}
  const Cell &operator[](std::size_t i) const noexcept {return cells_[i];}
  bool remember(Cell c) noexcept
  {
    if (!std::isfinite(c.x) || !std::isfinite(c.y)) return false;
    // Refresh recency for an existing cell; evict oldest on overflow.
    std::size_t i=0;
    while (i<size_ && !same(cells_[i],c)) ++i;
    const bool inserted=i==size_;
    if (i<size_ || size_==capacity) {
      if (i==size_) i=0;
      for (std::size_t j=i+1;j<size_;++j) cells_[j-1]=cells_[j];
      --size_;
    }
    cells_[size_++]=c;
    return inserted;
  }
  // Callback confirms live lethal cost and canonicalizes the cell center.
  // Remove cleared/outside cells; merge if coordinates now map to one cell.
  template<class Validate>
  void retain(Validate validate)
  {
    const auto old=cells_;
    const auto n=size_;
    clear();
    for (std::size_t i=0;i<n;++i) {
      Cell c=old[i];
      if (validate(c)) remember(c);
    }
  }
private:
  std::array<Cell,capacity> cells_{};
  std::size_t size_{0};
};
}  // namespace teb_local_planner
