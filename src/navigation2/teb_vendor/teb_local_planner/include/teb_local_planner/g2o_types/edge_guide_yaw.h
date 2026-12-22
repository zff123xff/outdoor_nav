// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include "teb_local_planner/g2o_types/base_teb_edges.h"
#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/path_progress.h"

namespace teb_local_planner
{
// Soft yaw reference, stored by value (no pointer into a mutable guide).
class EdgeGuideYaw : public BaseTebUnaryEdge<1, double, VertexPose>
{
public:
  EdgeGuideYaw() {setMeasurement(0.);}
  void computeError() override
  {
    const auto * pose = static_cast<const VertexPose*>(_vertices[0]);
    _error[0] = path_progress::wrapYaw(pose->theta()-_measurement);
  }
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace teb_local_planner
