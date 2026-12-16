// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include "teb_local_planner/g2o_types/edge_obstacle.h"
#include "teb_local_planner/segment_sampling.h"

namespace teb_local_planner
{
// One binary edge per relevant segment/obstacle pair. Alpha is immutable for
// a graph solve; the sampled pose and signed distance follow both vertices.
class EdgeSegmentObstacle :
  public BaseTebBinaryEdge<2, const Obstacle*, VertexPose, VertexPose>
{
public:
  EdgeSegmentObstacle() {_measurement=nullptr;}
  void setParameters(const TebConfig &cfg, const BaseRobotFootprintModel *model,
    const Obstacle *obstacle, double alpha)
  {
    cfg_=&cfg; model_=model; _measurement=obstacle; alpha_=alpha;
  }
  void computeError() override
  {
    TEB_ASSERT_MSG(cfg_ && model_ && _measurement, "EdgeSegmentObstacle missing parameters");
    const auto &a=static_cast<const VertexPose*>(_vertices[0])->pose();
    const auto &b=static_cast<const VertexPose*>(_vertices[1])->pose();
    const auto p=segment_sampling::interpolate(
      {a.x(),a.y(),a.theta()},{b.x(),b.y(),b.theta()},alpha_);
    const double d=model_->calculateDistance(PoseSE2(p.x,p.y,p.theta),_measurement);
    const double minimum=cfg_->obstacles.min_obstacle_dist;
    _error[0]=penaltyBoundFromBelow(d,minimum,cfg_->optim.penalty_epsilon);
    if (cfg_->optim.obstacle_cost_exponent!=1. && minimum>0.)
      _error[0]=minimum*std::pow(_error[0]/minimum,cfg_->optim.obstacle_cost_exponent);
    _error[1]=cfg_->obstacles.inflation_dist>minimum ?
      penaltyBoundFromBelow(d,cfg_->obstacles.inflation_dist,0.) : 0.;
    TEB_ASSERT_MSG(std::isfinite(_error[0]) && std::isfinite(_error[1]),
      "EdgeSegmentObstacle nonfinite residual");
  }
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
private:
  const BaseRobotFootprintModel *model_{nullptr};
  double alpha_{0.5};
};
}  // namespace teb_local_planner
