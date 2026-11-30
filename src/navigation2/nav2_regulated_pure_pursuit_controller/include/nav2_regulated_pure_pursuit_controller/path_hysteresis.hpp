// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#ifndef NAV2_REGULATED_PURE_PURSUIT_CONTROLLER__PATH_HYSTERESIS_HPP_
#define NAV2_REGULATED_PURE_PURSUIT_CONTROLLER__PATH_HYSTERESIS_HPP_

#include <cstdint>
#include <cstddef>
#include <functional>
#include <limits>
#include <string>
#include "nav_msgs/msg/path.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace nav2_regulated_pure_pursuit_controller
{
// Selects between an unchanged planner proposal and the still-valid previous route.
// It neither alters a planner's optimization objective nor creates a ROS interface.
class PathHysteresis
{
public:
  struct ProjectionTrace
  {
    bool valid{false};
    bool lineage_valid{false}, output_lineage_valid{false};
    bool connection_valid{true};
    uint64_t cycle_seq{0}, path_id{0}, lineage_id{0};
    uint64_t input_geometry_rev{0}, output_geometry_rev{0};
    size_t segment_idx{0}, input_points{0}, output_points{0};
    size_t guide_output_points{0}, final_selected_points{0};
    double project_t{0.0}, project_error{0.0};
    double local_s{0.0}, base_s{std::numeric_limits<double>::quiet_NaN()};
    double projected_x{0.0}, projected_y{0.0};
    double segment_yaw{0.0}, robot_x{0.0}, robot_y{0.0}, robot_yaw{0.0};
    int32_t robot_stamp_sec{0};
    uint32_t robot_stamp_nanosec{0};
    std::string robot_frame;
    double input_first_x{std::numeric_limits<double>::quiet_NaN()};
    double input_first_y{std::numeric_limits<double>::quiet_NaN()};
    double input_second_x{std::numeric_limits<double>::quiet_NaN()};
    double input_second_y{std::numeric_limits<double>::quiet_NaN()};
    double output_first_x{std::numeric_limits<double>::quiet_NaN()};
    double output_first_y{std::numeric_limits<double>::quiet_NaN()};
    double output_second_x{std::numeric_limits<double>::quiet_NaN()};
    double output_second_y{std::numeric_limits<double>::quiet_NaN()};
    double output_third_x{std::numeric_limits<double>::quiet_NaN()};
    double output_third_y{std::numeric_limits<double>::quiet_NaN()};
    double connection_length{std::numeric_limits<double>::quiet_NaN()};
    double connection_yaw{std::numeric_limits<double>::quiet_NaN()};
    double connection_yaw_error{std::numeric_limits<double>::quiet_NaN()};
    std::string selected_source;
  };
  struct Decision
  {
    uint64_t current_id{0}, candidate_id{0};
    double current_cost{std::numeric_limits<double>::infinity()};
    double candidate_cost{std::numeric_limits<double>::infinity()};
    bool current_valid{false}, candidate_valid{false}, switched{false};
    std::string reason;
    ProjectionTrace projection;
  };
  using SafetyCheck = std::function<bool(double, double, double)>;
  bool enabled{true};
  // Weighted metres: 1.0 is approximately half a metre in free space (w_euc=2).
  double switch_penalty{1.0};
  double min_switch_interval{2.0};
  // Keep the selected route while it is collision-free. A completed local
  // horizon may still be extended so the controller can keep moving.
  bool switch_only_on_obstacle{false};
  bool block_inscribed_cost{true};

  void reset();
  void setGoal(const nav_msgs::msg::Path & guide);
  const Decision & decision() const {return decision_;}
  uint64_t currentId() const {return current_id_;}

  nav_msgs::msg::Path select(
    const nav_msgs::msg::Path & candidate,
    const geometry_msgs::msg::PoseStamped & robot,
    nav2_costmap_2d::Costmap2D & map, double now,
    double euclidean_weight, double traversal_weight,
    const SafetyCheck & retained_safety = {}, uint64_t cycle_seq = 0);

  // Shared scoring for both paths; independent of waypoint density and map resolution.
  double score(
    const nav_msgs::msg::Path & path, nav2_costmap_2d::Costmap2D & map,
    double euclidean_weight, double traversal_weight,
    const SafetyCheck & safety = {}) const;
  bool sameRoute(
    const nav_msgs::msg::Path & a, const nav_msgs::msg::Path & b,
    nav2_costmap_2d::Costmap2D & map) const;

private:
  nav_msgs::msg::Path remaining(
    const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & robot,
    const geometry_msgs::msg::PoseStamped & goal,
    nav2_costmap_2d::Costmap2D & map, nav_msgs::msg::Path * guide,
    ProjectionTrace * trace = nullptr) const;
  nav_msgs::msg::Path selected_;
  geometry_msgs::msg::PoseStamped goal_;
  std::string frame_;
  bool have_goal_{false};
  uint64_t current_id_{0}, next_id_{1};
  uint64_t geometry_revision_{0}, next_geometry_revision_{1};
  uint64_t lineage_id_{0}, next_lineage_id_{1};
  double base_s_{0.0};
  bool lineage_valid_{false};
  double last_switch_{0.0};
  Decision decision_;
};
}  // namespace nav2_regulated_pure_pursuit_controller
#endif
