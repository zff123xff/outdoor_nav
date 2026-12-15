// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#ifndef NAV2_CORE__PROJECTED_GUIDE_CONTROLLER_HPP_
#define NAV2_CORE__PROJECTED_GUIDE_CONTROLLER_HPP_
#include "nav_msgs/msg/path.hpp"

namespace nav2_core
{
// Optional interface for a controller consuming an already projected guide.
// Kept separate from Controller so existing plugin vtables do not change.
class ProjectedGuideController
{
public:
  virtual ~ProjectedGuideController() = default;
  // Same mission path as the last setPlan, expressed in the local frame
  // using a single committed correction for this control cycle.
  virtual void setProjectedGuide(const nav_msgs::msg::Path & guide, bool reset_band) = 0;
};
}
#endif
