// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <cstdint>
#include <vector>
namespace nav2_costmap_2d
{
// Optional interface; no changes to Layer's vtable. World coordinates remain
// valid across grid-aligned rolling-origin shifts. Only committed current
// observation hits that satisfy the layer's lethal marking policy are exposed.
struct CurrentObstacleCell {double x, y;};
struct CurrentObstacleSnapshot
{
  int64_t stamp_ns{0};
  std::vector<CurrentObstacleCell> cells;
};
class CurrentObstacleSource
{
public:
  virtual ~CurrentObstacleSource() = default;
  virtual bool currentObstacleSnapshotEnabled() const noexcept = 0;
  virtual bool copyCurrentObstacleSnapshot(CurrentObstacleSnapshot &out) = 0;
};
}  // namespace nav2_costmap_2d
