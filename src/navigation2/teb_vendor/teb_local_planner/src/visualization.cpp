/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016,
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

// ros stuff
#include "teb_local_planner/visualization.h"
#include "teb_local_planner/optimal_planner.h"
#include <chrono>
#include <exception>
#include <algorithm>

namespace teb_local_planner
{

static nav_msgs::msg::Path makePlan(const std::vector<geometry_msgs::msg::PoseStamped>& path)
{
  nav_msgs::msg::Path msg;
  if (!path.empty()) {
    msg.header = path.front().header;
    msg.poses = path;
  }
  return msg;
}

TebVisualization::TebVisualization(const rclcpp_lifecycle::LifecycleNode::SharedPtr & nh, const TebConfig& cfg) : nh_(nh), cfg_(&cfg), initialized_(false)
{
}

TebVisualization::~TebVisualization()
{
  stopWorker(false);
}

void TebVisualization::beginCycle() noexcept
{
  staging_.clear();
}

void TebVisualization::finishCycle() noexcept
{
  try {
    if (!staging_.empty()) mailbox_.submit(std::move(staging_));
  } catch (...) {
    // Diagnostic memory/queue failure must not change the control result.
  }
  staging_.clear();
}

void TebVisualization::stopWorker(bool drain)
{
  mailbox_.close(drain);
  if (worker_.joinable()) worker_.join();
  staging_.clear();
}

void TebVisualization::publishLoop() noexcept
{
  using Clock = std::chrono::steady_clock;
  std::size_t replaced=0, batches=0, errors=0;
  double max_publish_ms=0.;
  auto last_report=Clock::now();
  try {
    PublishBatch batch;
    while (mailbox_.waitTake(batch, replaced)) {
      const auto start=Clock::now();
      for (const auto &job : batch) {
        try {job();} catch (...) {++errors;}
      }
      batch.clear();
      ++batches;
      max_publish_ms=std::max(max_publish_ms,
        std::chrono::duration<double,std::milli>(Clock::now()-start).count());
      const auto now=Clock::now();
      if (now-last_report >= std::chrono::seconds(5)) {
        RCLCPP_INFO(nh_->get_logger(),
          "[TEB_VIS_ASYNC] published_batches=%zu replaced_total=%zu errors=%zu max_publish_ms=%.2f",
          batches, replaced, errors, max_publish_ms);
        batches=errors=0;
        max_publish_ms=0.;
        last_report=now;
      }
    }
  } catch (...) {
    // Do not let exceptions escape the thread; stop accepting debug batches.
    try {mailbox_.close(false);} catch (...) {}
  }
}

void TebVisualization::publishGlobalPlan(const std::vector<geometry_msgs::msg::PoseStamped>& global_plan) const
{
  if ( printErrorWhenNotInitialized() )
    return;
  if (!global_plan.empty()) stageMessage(global_plan_pub_, makePlan(global_plan));
}

void TebVisualization::publishLocalPlan(const std::vector<geometry_msgs::msg::PoseStamped>& local_plan) const
{
  if ( printErrorWhenNotInitialized() )
    return;
  if (!local_plan.empty()) stageMessage(local_plan_pub_, makePlan(local_plan));
}

void TebVisualization::publishGuideCheck(
    const std::vector<geometry_msgs::msg::PoseStamped>& guide,
    const std::vector<geometry_msgs::msg::Point>& footprint, bool hit,
    double hit_x, double hit_y, double resolution) const
{
  using Marker = visualization_msgs::msg::Marker;
  auto path = makePlan(guide);
  path.header.frame_id = cfg_->map_frame;
  path.header.stamp = nh_->now();
  for (auto & pose : path.poses) {
    pose.header = path.header;
  }

  visualization_msgs::msg::MarkerArray checks;
  Marker outline;
  outline.header = path.header;
  outline.ns = "endpoint_footprint";
  outline.type = Marker::LINE_STRIP;
  outline.action = Marker::DELETE;
  outline.pose.orientation.w = 1.;
  outline.scale.x = 0.035;
  outline.color.r = 1.f;
  outline.color.g = hit ? 0.f : 0.8f;
  outline.color.a = 1.f;
  outline.lifetime.sec = 1;
  if (!guide.empty() && !footprint.empty()) {
    outline.action = Marker::ADD;
    outline.pose = guide.back().pose;
    outline.points = footprint;
    outline.points.push_back(footprint.front());
  }
  checks.markers.push_back(std::move(outline));

  Marker cell;
  cell.header = path.header;
  cell.ns = "endpoint_lethal_cell";
  cell.type = Marker::CUBE;
  cell.action = hit ? Marker::ADD : Marker::DELETE;
  cell.pose.orientation.w = 1.;
  cell.pose.position.x = hit_x;
  cell.pose.position.y = hit_y;
  if (!guide.empty()) cell.pose.position.z = guide.back().pose.position.z;
  cell.scale.x = cell.scale.y = resolution;
  cell.scale.z = 0.08;
  cell.color.r = cell.color.a = 1.f;
  cell.lifetime.sec = 1;
  checks.markers.push_back(std::move(cell));
  stageMessage(guide_pub_, std::move(path));
  stageMessage(check_pub_, std::move(checks));
}

bool TebVisualization::publishCandidatePlan(const TimedElasticBand& teb) const
{
  if (!candidate_plan_pub_ || !candidate_plan_pub_->is_activated() || teb.sizePoses() < 2) {
    return false;
  }
  nav_msgs::msg::Path path;
  path.header.frame_id = cfg_->map_frame;
  path.header.stamp = nh_->now();
  for (int i = 0; i < teb.sizePoses(); ++i) {
    const auto & p = teb.Pose(i);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.theta())) {
      return false;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    p.toPoseMsg(pose.pose);
    path.poses.push_back(pose);
  }
  stageMessage(candidate_plan_pub_, std::move(path));
  return true;
}

void TebVisualization::clearCandidatePlan() const
{
  if (!candidate_plan_pub_ || !candidate_plan_pub_->is_activated()) {return;}
  nav_msgs::msg::Path path;
  path.header.frame_id = cfg_->map_frame;
  path.header.stamp = nh_->now();
  stageMessage(candidate_plan_pub_, std::move(path));
}

void TebVisualization::clearLocalPlan() const
{
  if (!local_plan_pub_ || !local_plan_pub_->is_activated()) {return;}
  nav_msgs::msg::Path path;
  path.header.frame_id = cfg_->map_frame;
  path.header.stamp = nh_->now();
  stageMessage(local_plan_pub_, path);
  if (teb_poses_pub_ && teb_poses_pub_->is_activated()) {
    geometry_msgs::msg::PoseArray poses;
    poses.header = path.header;
    stageMessage(teb_poses_pub_, std::move(poses));
  }
}

void TebVisualization::publishLocalPlanAndPoses(const TimedElasticBand& teb) const
{
  if ( printErrorWhenNotInitialized() )
    return;
  
    // create path msg
    nav_msgs::msg::Path teb_path;
    teb_path.header.frame_id = cfg_->map_frame;
    teb_path.header.stamp = nh_->now();
    
    // create pose_array (along trajectory)
    geometry_msgs::msg::PoseArray teb_poses;
    teb_poses.header.frame_id = teb_path.header.frame_id;
    teb_poses.header.stamp = teb_path.header.stamp;
    
    // fill path msgs with teb configurations
    for (int i=0; i < teb.sizePoses(); i++)
    {
      geometry_msgs::msg::PoseStamped pose;

      pose.header.frame_id = teb_path.header.frame_id;
      pose.header.stamp = teb_path.header.stamp;
      teb.Pose(i).toPoseMsg(pose.pose);
      pose.pose.position.z = cfg_->hcp.visualize_with_time_as_z_axis_scale*teb.getSumOfTimeDiffsUpToIdx(i);
      teb_path.poses.push_back(pose);
      teb_poses.poses.push_back(pose.pose);
    }
    stageMessage(local_plan_pub_, std::move(teb_path));
    stageMessage(teb_poses_pub_, std::move(teb_poses));
}



void TebVisualization::publishRobotFootprintModel(const PoseSE2& current_pose, const BaseRobotFootprintModel& robot_model, const std::string& ns,
                                                  const std_msgs::msg::ColorRGBA &color)
{
  if ( printErrorWhenNotInitialized() )
    return;
  
  std::vector<visualization_msgs::msg::Marker> markers;
  robot_model.visualizeRobot(current_pose, markers, color);
  if (markers.empty())
    return;
  
  int idx = 1000000;  // avoid overshadowing by obstacles
  for (std::vector<visualization_msgs::msg::Marker>::iterator marker_it = markers.begin(); marker_it != markers.end(); ++marker_it, ++idx)
  {
    marker_it->header.frame_id = cfg_->map_frame;
    marker_it->header.stamp = nh_->now();
    marker_it->action = visualization_msgs::msg::Marker::ADD;
    marker_it->ns = ns;
    marker_it->id = idx;
    marker_it->lifetime = rclcpp::Duration(2, 0);
    stageMessage(teb_marker_pub_, std::move(*marker_it));
  }
  
}

void TebVisualization::publishInfeasibleRobotPose(const PoseSE2& current_pose, const BaseRobotFootprintModel& robot_model)
{
  publishRobotFootprintModel(current_pose, robot_model, "InfeasibleRobotPoses", toColorMsg(0.5, 0.8, 0.0, 0.0));
}


void TebVisualization::publishObstacles(const ObstContainer& obstacles) const
{
  if ( obstacles.empty() || printErrorWhenNotInitialized() )
    return;
  
  // Visualize point obstacles
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = cfg_->map_frame;
    marker.header.stamp = nh_->now();
    marker.ns = "PointObstacles";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.lifetime = rclcpp::Duration(2, 0);
    marker.pose.orientation.w = 1.0;
    
    for (ObstContainer::const_iterator obst = obstacles.begin(); obst != obstacles.end(); ++obst)
    {
      std::shared_ptr<PointObstacle> pobst = std::dynamic_pointer_cast<PointObstacle>(*obst);
      if (!pobst)
        continue;

      if (cfg_->hcp.visualize_with_time_as_z_axis_scale < 0.001)
      {
        geometry_msgs::msg::Point point;
        point.x = pobst->x();
        point.y = pobst->y();
        point.z = 0;
        marker.points.push_back(point);
      }
      else // Spatiotemporally point obstacles become a line
      {
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        geometry_msgs::msg::Point start;
        start.x = pobst->x();
        start.y = pobst->y();
        start.z = 0;
        marker.points.push_back(start);

        geometry_msgs::msg::Point end;
        double t = 20;
        Eigen::Vector2d pred;
        pobst->predictCentroidConstantVelocity(t, pred);
        end.x = pred[0];
        end.y = pred[1];
        end.z = cfg_->hcp.visualize_with_time_as_z_axis_scale*t;
        marker.points.push_back(end);
      }
    }
    
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;

    stageMessage(teb_marker_pub_, std::move(marker));
  }
  
  // Visualize circular obstacles
  {
    std::size_t idx = 0;
    for (ObstContainer::const_iterator obst = obstacles.begin(); obst != obstacles.end(); ++obst)
    {
      std::shared_ptr<CircularObstacle> pobst = std::dynamic_pointer_cast<CircularObstacle>(*obst);
      if (!pobst)
        continue;

      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = cfg_->map_frame;
      marker.header.stamp = nh_->now();
      marker.ns = "CircularObstacles";
      marker.id = idx++;
      marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.lifetime = rclcpp::Duration(2, 0);
      geometry_msgs::msg::Point point;
      point.x = pobst->x();
      point.y = pobst->y();
      point.z = 0;
      marker.points.push_back(point);

      marker.scale.x = pobst->radius();
      marker.scale.y = pobst->radius();
      marker.color.a = 1.0;
      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.0;

      stageMessage(teb_marker_pub_, std::move(marker));
    }
  }

  // Visualize line obstacles
  {
    std::size_t idx = 0;
    for (ObstContainer::const_iterator obst = obstacles.begin(); obst != obstacles.end(); ++obst)
    {	
      std::shared_ptr<LineObstacle> pobst = std::dynamic_pointer_cast<LineObstacle>(*obst);
      if (!pobst)
        continue;
      
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = cfg_->map_frame;
      marker.header.stamp = nh_->now();
      marker.ns = "LineObstacles";
      marker.id = idx++;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.lifetime = rclcpp::Duration(2, 0);
      marker.pose.orientation.w = 1.0;

      geometry_msgs::msg::Point start;
      start.x = pobst->start().x();
      start.y = pobst->start().y();
      start.z = 0;
      marker.points.push_back(start);
      geometry_msgs::msg::Point end;
      end.x = pobst->end().x();
      end.y = pobst->end().y();
      end.z = 0;
      marker.points.push_back(end);
  
      marker.scale.x = 0.1;
      marker.scale.y = 0.1;
      marker.color.a = 1.0;
      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.0;
      
      stageMessage(teb_marker_pub_, std::move(marker));
    }
  }
  

  // Visualize polygon obstacles
  {
    std::size_t idx = 0;
    for (ObstContainer::const_iterator obst = obstacles.begin(); obst != obstacles.end(); ++obst)
    {	
      std::shared_ptr<PolygonObstacle> pobst = std::dynamic_pointer_cast<PolygonObstacle>(*obst);
      if (!pobst)
        continue;
      
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = cfg_->map_frame;
      marker.header.stamp = nh_->now();
      marker.ns = "PolyObstacles";
      marker.id = idx++;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.lifetime = rclcpp::Duration(2, 0);
      marker.pose.orientation.w = 1.0;
      
      for (Point2dContainer::const_iterator vertex = pobst->vertices().begin(); vertex != pobst->vertices().end(); ++vertex)
      {
        geometry_msgs::msg::Point point;
        point.x = vertex->x();
        point.y = vertex->y();
        point.z = 0;
        marker.points.push_back(point);
      }
      
      // Also add last point to close the polygon
      // but only if polygon has more than 2 points (it is not a line)
      if (pobst->vertices().size() > 2)
      {
        geometry_msgs::msg::Point point;
        point.x = pobst->vertices().front().x();
        point.y = pobst->vertices().front().y();
        point.z = 0;
        marker.points.push_back(point);
      }
      marker.scale.x = 0.1;
      marker.scale.y = 0.1;
      marker.color.a = 1.0;
      marker.color.r = 1.0;
      marker.color.g = 0.0;
      marker.color.b = 0.0;
      
      stageMessage(teb_marker_pub_, std::move(marker));
    }
  }
}


void TebVisualization::publishViaPoints(const std::vector< Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> >& via_points, const std::string& ns) const
{
  if ( via_points.empty() || printErrorWhenNotInitialized() )
    return;
  
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = cfg_->map_frame;
  marker.header.stamp = nh_->now();
  marker.ns = ns;
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.lifetime = rclcpp::Duration(2, 0);
  marker.pose.orientation.w = 1.0;
  
  for (std::size_t i=0; i < via_points.size(); ++i)
  {
    geometry_msgs::msg::Point point;
    point.x = via_points[i].x();
    point.y = via_points[i].y();
    point.z = 0;
    marker.points.push_back(point);
  }
  
  marker.scale.x = 0.1;
  marker.scale.y = 0.1;
  marker.color.a = 1.0;
  marker.color.r = 0.0;
  marker.color.g = 0.0;
  marker.color.b = 1.0;

  stageMessage(teb_marker_pub_, std::move(marker));
}

void TebVisualization::publishTebContainer(const TebOptPlannerContainer& teb_planner, const std::string& ns)
{
if ( printErrorWhenNotInitialized() )
    return;
  
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = cfg_->map_frame;
  marker.header.stamp = nh_->now();
  marker.ns = ns;
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  
  // Iterate through teb pose sequence
  for( TebOptPlannerContainer::const_iterator it_teb = teb_planner.begin(); it_teb != teb_planner.end(); ++it_teb )
  {	  
    // iterate single poses
    PoseSequence::const_iterator it_pose = it_teb->get()->teb().poses().begin();
    TimeDiffSequence::const_iterator it_timediff = it_teb->get()->teb().timediffs().begin();
    PoseSequence::const_iterator it_pose_end = it_teb->get()->teb().poses().end();
    std::advance(it_pose_end, -1); // since we are interested in line segments, reduce end iterator by one.
    double time = 0;

    while (it_pose != it_pose_end)
    {
      geometry_msgs::msg::Point point_start;
      point_start.x = (*it_pose)->x();
      point_start.y = (*it_pose)->y();
      point_start.z = cfg_->hcp.visualize_with_time_as_z_axis_scale*time;
      marker.points.push_back(point_start);

      time += (*it_timediff)->dt();

      geometry_msgs::msg::Point point_end;
      point_end.x = (*boost::next(it_pose))->x();
      point_end.y = (*boost::next(it_pose))->y();
      point_end.z = cfg_->hcp.visualize_with_time_as_z_axis_scale*time;
      marker.points.push_back(point_end);
      ++it_pose;
      ++it_timediff;
    }
  }
  marker.scale.x = 0.01;
  marker.color.a = 1.0;
  marker.color.r = 0.5;
  marker.color.g = 1.0;
  marker.color.b = 0.0;

  stageMessage(teb_marker_pub_, std::move(marker));
}

void TebVisualization::publishFeedbackMessage(const std::vector< std::shared_ptr<TebOptimalPlanner> >& teb_planners,
                                              unsigned int selected_trajectory_idx, const ObstContainer& obstacles)
{
  teb_msgs::msg::FeedbackMsg msg;
  msg.header.stamp = nh_->now();
  msg.header.frame_id = cfg_->map_frame;
  msg.selected_trajectory_idx = selected_trajectory_idx;
  
  
  msg.trajectories.resize(teb_planners.size());
  
  // Iterate through teb pose sequence
  std::size_t idx_traj = 0;
  for( TebOptPlannerContainer::const_iterator it_teb = teb_planners.begin(); it_teb != teb_planners.end(); ++it_teb, ++idx_traj )
  {   
    msg.trajectories[idx_traj].header = msg.header;
    it_teb->get()->getFullTrajectory(msg.trajectories[idx_traj].trajectory);
  }
  
  // add obstacles
  msg.obstacles_msg.obstacles.resize(obstacles.size());
  for (std::size_t i=0; i<obstacles.size(); ++i)
  {
    msg.obstacles_msg.header = msg.header;

    // copy polygon
    msg.obstacles_msg.obstacles[i].header = msg.header;
    obstacles[i]->toPolygonMsg(msg.obstacles_msg.obstacles[i].polygon);

    // copy id
    msg.obstacles_msg.obstacles[i].id = i; // TODO: we do not have any id stored yet

    // orientation
    //msg.obstacles_msg.obstacles[i].orientation =; // TODO

    // copy velocities
    obstacles[i]->toTwistWithCovarianceMsg(msg.obstacles_msg.obstacles[i].velocities);
  }
  
  stageMessage(feedback_pub_, std::move(msg));
}

void TebVisualization::publishFeedbackMessage(const TebOptimalPlanner& teb_planner, const ObstContainer& obstacles)
{
  teb_msgs::msg::FeedbackMsg msg;
  msg.header.stamp = nh_->now();
  msg.header.frame_id = cfg_->map_frame;
  msg.selected_trajectory_idx = 0;
  
  msg.trajectories.resize(1);
  msg.trajectories.front().header = msg.header;
  teb_planner.getFullTrajectory(msg.trajectories.front().trajectory);
 
  // add obstacles
  msg.obstacles_msg.obstacles.resize(obstacles.size());
  for (std::size_t i=0; i<obstacles.size(); ++i)
  {
    msg.obstacles_msg.header = msg.header;

    // copy polygon
    msg.obstacles_msg.obstacles[i].header = msg.header;
    obstacles[i]->toPolygonMsg(msg.obstacles_msg.obstacles[i].polygon);

    // copy id
    msg.obstacles_msg.obstacles[i].id = i; // TODO: we do not have any id stored yet

    // orientation
    //msg.obstacles_msg.obstacles[i].orientation =; // TODO

    // copy velocities
    obstacles[i]->toTwistWithCovarianceMsg(msg.obstacles_msg.obstacles[i].velocities);
  }
  
  stageMessage(feedback_pub_, std::move(msg));
}

std_msgs::msg::ColorRGBA TebVisualization::toColorMsg(double a, double r, double g, double b)
{
  std_msgs::msg::ColorRGBA color;
  color.a = a;
  color.r = r;
  color.g = g;
  color.b = b;
  return color;
}

bool TebVisualization::printErrorWhenNotInitialized() const
{
  if (!initialized_)
  {
    RCLCPP_ERROR(nh_->get_logger(), "TebVisualization class not initialized. You must call initialize or an appropriate constructor");
    return true;
  }
  return false;
}

nav2_util::CallbackReturn TebVisualization::on_configure()
{
  // register topics
  global_plan_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("teb_global_plan", 1);;
  local_plan_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("teb_local_plan",1);
  candidate_plan_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("teb_candidate_plan",1);
  guide_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("teb_local_guide", 1);
  check_pub_ = nh_->create_publisher<visualization_msgs::msg::MarkerArray>("teb_endpoint_check", 1);
  teb_poses_pub_ = nh_->create_publisher<geometry_msgs::msg::PoseArray>("teb_poses", 1);
  teb_marker_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("teb_markers", 1);
  feedback_pub_ = nh_->create_publisher<teb_msgs::msg::FeedbackMsg>("teb_feedback", 1);

  initialized_ = true;
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn 
TebVisualization::on_activate()
{
  global_plan_pub_->on_activate();
  local_plan_pub_->on_activate();
  candidate_plan_pub_->on_activate();
  guide_pub_->on_activate();
  check_pub_->on_activate();
  teb_poses_pub_->on_activate();
  teb_marker_pub_->on_activate();
  feedback_pub_->on_activate();
  mailbox_.open();
  worker_ = std::thread(&TebVisualization::publishLoop, this);
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn 
TebVisualization::on_deactivate()
{
  // The action loop has stopped. Drain a final empty candidate/local
  // snapshot, then join before touching lifecycle publisher state.
  beginCycle();
  try {
    publishGuideCheck({}, {}, false, 0., 0., 0.);
    clearCandidatePlan();
    clearLocalPlan();
  } catch (...) {}
  finishCycle();
  stopWorker(true);
  global_plan_pub_->on_deactivate();
  candidate_plan_pub_->on_deactivate();
  guide_pub_->on_deactivate();
  check_pub_->on_deactivate();
  local_plan_pub_->on_deactivate();
  teb_poses_pub_->on_deactivate();
  teb_marker_pub_->on_deactivate();
  feedback_pub_->on_deactivate();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn 
TebVisualization::on_cleanup()
{
  stopWorker(false);
  initialized_ = false;
  global_plan_pub_.reset();
  local_plan_pub_.reset();
  candidate_plan_pub_.reset();
  guide_pub_.reset();
  check_pub_.reset();
  teb_poses_pub_.reset();
  teb_marker_pub_.reset();
  feedback_pub_.reset();

  return nav2_util::CallbackReturn::SUCCESS;
}

} // namespace teb_local_planner
