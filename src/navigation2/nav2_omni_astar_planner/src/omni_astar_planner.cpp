// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include "nav2_omni_astar_planner/se2_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_omni_astar_planner
{
class OmniAStarPlanner : public SE2Planner
{
public:
  OmniAStarPlanner() : SE2Planner("OMNI_ASTAR") {}

protected:
  omni::Result solve(
    const omni::Grid & grid, omni::Pose start, omni::Pose goal,
    double a, double b, const omni::Options & options) override
  {
    return omni::plan(grid,start,goal,a,b,options);
  }
};
}  // namespace nav2_omni_astar_planner
PLUGINLIB_EXPORT_CLASS(nav2_omni_astar_planner::OmniAStarPlanner, nav2_core::GlobalPlanner)
