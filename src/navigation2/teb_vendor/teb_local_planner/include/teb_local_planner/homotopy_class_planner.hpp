/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2017,
 *  TU Dortmund - Institute of Control Theory and Systems Engineering.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the institute nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christoph Rösmann
 *********************************************************************/

#include "teb_local_planner/homotopy_class_planner.h"
#include "teb_local_planner/h_signature.h"

namespace teb_local_planner
{
  
  
template<typename BidirIter, typename Fun>
EquivalenceClassPtr HomotopyClassPlanner::calculateEquivalenceClass(BidirIter path_start, BidirIter path_end, Fun fun_cplx_point, const ObstContainer* obstacles,
                                                                    boost::optional<TimeDiffSequence::iterator> timediff_start, boost::optional<TimeDiffSequence::iterator> timediff_end)
{
  if (winding_basis_) {
    winding::Points path;
    for (auto it = path_start; it != path_end; ++it) {
      const auto p = fun_cplx_point(*it);
      path.push_back({double(p.real()), double(p.imag())});
    }
    return std::make_shared<winding::Signature>(winding_basis_, path);
  }
  if(cfg_->obstacles.include_dynamic_obstacles)
  {
    HSignature3d* H = new HSignature3d(*cfg_);
    H->calculateHSignature(path_start, path_end, fun_cplx_point, obstacles, timediff_start, timediff_end);
    return EquivalenceClassPtr(H);
  }
  else
  {
    HSignature* H = new HSignature(*cfg_);
    H->calculateHSignature(path_start, path_end, fun_cplx_point, obstacles);
    return EquivalenceClassPtr(H);
  }
}


template<typename BidirIter, typename Fun>
TebOptimalPlannerPtr HomotopyClassPlanner::addAndInitNewTeb(BidirIter path_start, BidirIter path_end, Fun fun_position, double start_orientation, double goal_orientation, const geometry_msgs::msg::Twist* start_velocity, bool free_goal_vel)
{
  TebOptimalPlannerPtr candidate = TebOptimalPlannerPtr( new TebOptimalPlanner(node_, *cfg_, obstacles_));

  if (cfg_->robot.max_vel_y > 0. && !cfg_->trajectory.global_plan_overwrite_orientation) {
    // Alternative topology seeds have positions only. Interpolate body yaw
    // independently rather than forcing the robot to follow each chord.
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    double total = 0.;
    for (auto it=path_start; it!=path_end; ++it) {
      const auto point=fun_position(*it);
      geometry_msgs::msg::PoseStamped p;
      p.pose.position.x=point.x(); p.pose.position.y=point.y();
      if (!poses.empty()) {
        total+=std::hypot(p.pose.position.x-poses.back().pose.position.x,
                         p.pose.position.y-poses.back().pose.position.y);
      }
      poses.push_back(p);
    }
    double arc=0.;
    for (std::size_t i=0;i<poses.size();++i) {
      if (i>0) {
        arc+=std::hypot(poses[i].pose.position.x-poses[i-1].pose.position.x,
                       poses[i].pose.position.y-poses[i-1].pose.position.y);
      }
      const double f=total>1e-9 ? arc/total : (i+1==poses.size() ? 1. : 0.);
      const double yaw=start_orientation+f*g2o::normalize_theta(goal_orientation-start_orientation);
      poses[i].pose.orientation.z=std::sin(.5*yaw);
      poses[i].pose.orientation.w=std::cos(.5*yaw);
    }
    candidate->teb().initTrajectoryToGoal(poses, cfg_->robot.max_vel_x, cfg_->robot.max_vel_theta,
      false, cfg_->trajectory.min_samples, false, cfg_->robot.max_vel_y, cfg_->robot.max_vel_x_backwards);
  } else {
    candidate->teb().initTrajectoryToGoal(path_start, path_end, fun_position, cfg_->robot.max_vel_x, cfg_->robot.max_vel_theta,
      cfg_->robot.acc_lim_x, cfg_->robot.acc_lim_theta, start_orientation, goal_orientation, cfg_->trajectory.min_samples,
      cfg_->trajectory.allow_init_with_backwards_motion);
  }

  if (start_velocity)
    candidate->setVelocityStart(*start_velocity);

  EquivalenceClassPtr H = calculateEquivalenceClass(candidate->teb().poses().begin(), candidate->teb().poses().end(), getCplxFromVertexPosePtr, obstacles_,
                                                    candidate->teb().timediffs().begin(), candidate->teb().timediffs().end());

  
  if (free_goal_vel)
    candidate->setVelocityGoalFree();

  if(addEquivalenceClassIfNew(H))
  {
    tebs_.push_back(candidate);
    return tebs_.back();
  }

  // If the candidate constitutes no new equivalence class, return a null pointer
  return TebOptimalPlannerPtr();
}
  
} // namespace teb_local_planner


