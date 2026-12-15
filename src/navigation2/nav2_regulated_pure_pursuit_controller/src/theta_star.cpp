//  Copyright 2020 Anshumaan Singh
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//  http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#include <vector>
#include <stdexcept>
#include "nav2_regulated_pure_pursuit_controller/theta_star.hpp"

namespace theta_star
{

ThetaStar::ThetaStar()
: w_traversal_cost_(10.0),
  w_euc_cost_(0.5),
  w_heuristic_cost_(1.0),
  how_many_corners_(8),
  allow_unknown_(true),
  size_x_(0),
  size_y_(0),
  index_generated_(0)
{
}

void ThetaStar::setStartAndGoal(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  valid_start_goal_ = false;
  unsigned int s[2]{}, d[2]{};
  if (costmap_ == nullptr || start.header.frame_id.empty() || start.header.frame_id != goal.header.frame_id ||
    !std::isfinite(start.pose.position.x) || !std::isfinite(start.pose.position.y) ||
    !std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y) ||
    !costmap_->worldToMap(start.pose.position.x, start.pose.position.y, s[0], s[1]) ||
    !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, d[0], d[1]))
  {
    return;
  }
  src_ = {static_cast<int>(s[0]), static_cast<int>(s[1])};
  dst_ = {static_cast<int>(d[0]), static_cast<int>(d[1])};
  start_world_ = {start.pose.position.x, start.pose.position.y};
  valid_start_goal_ = true;
}

bool ThetaStar::generatePath(std::vector<coordsW> & raw_path)
{
  raw_path.clear();
  clearQueue();
  nodes_opened = 0;
  if (isUnsafeToPlan() || budgetExpired()) {
    return false;
  }
  resetContainers();
  addToNodesData(index_generated_);
  double src_g_cost = getTraversalCost(src_.x, src_.y), src_h_cost = getHCost(src_.x, src_.y);
  nodes_data_[index_generated_] =
  {src_.x, src_.y, src_g_cost, src_h_cost, &nodes_data_[index_generated_], true,
    src_g_cost + src_h_cost};
  queue_.push({&nodes_data_[index_generated_], nodes_data_[index_generated_].f});
  addIndex(src_.x, src_.y, &nodes_data_[index_generated_]);
  index_generated_++;
  nodes_opened = 0;

  // Pop exactly once per iteration. An empty queue after popping the goal
  // does not mean that the search failed.
  while (!queue_.empty()) {
    if (budgetExpired()) {clearQueue(); return false;}
    const auto entry = queue_.top();
    queue_.pop();
    tree_node * curr_data = entry.node;
    if (!curr_data->is_in_queue || entry.f != curr_data->f) {
      continue;  // a better priority was inserted after this entry
    }
    nodes_opened++;
    resetParent(curr_data);
    if (budgetExpired()) {clearQueue(); return false;}
    if (isGoal(*curr_data)) {
      backtrace(raw_path, curr_data);
      clearQueue();
      if (raw_path.empty()) {
        return false;
      }
      // The robot start is continuous; grid centers are search coordinates.
      raw_path.front() = start_world_;
      return true;
    }
    setNeighbors(curr_data);
  }

  return false;
}

void ThetaStar::resetParent(tree_node * curr_data)
{
  double g_cost, los_cost = 0;
  curr_data->is_in_queue = false;
  const tree_node * curr_par = curr_data->parent_id;
  const tree_node * maybe_par = curr_par->parent_id;

  if (edgeSafe(maybe_par->x, maybe_par->y, curr_data->x, curr_data->y) &&
    losCheck(curr_data->x, curr_data->y, maybe_par->x, maybe_par->y, los_cost))
  {
    g_cost = maybe_par->g +
      getEuclideanCost(curr_data->x, curr_data->y, maybe_par->x, maybe_par->y) + los_cost;

    if (g_cost < curr_data->g) {
      curr_data->parent_id = maybe_par;
      curr_data->g = g_cost;
      curr_data->f = g_cost + curr_data->h;
    }
  }
}

void ThetaStar::setNeighbors(const tree_node * curr_data)
{
  int mx, my;
  tree_node * m_id = nullptr;
  double g_cost, h_cost, cal_cost;

  for (int i = 0; i < std::min(how_many_corners_, 8); i++) {
    if (budgetExpired()) {return;}
    mx = curr_data->x + moves[i].x;
    my = curr_data->y + moves[i].y;

    if (withinLimits(mx, my)) {
      if (!isSafe(mx, my)) {
        continue;
      }
      if (moves[i].x != 0 && moves[i].y != 0 &&
        (!isSafe(curr_data->x + moves[i].x, curr_data->y) ||
        !isSafe(curr_data->x, curr_data->y + moves[i].y)))
      {
        continue;
      }
    } else {
      continue;
    }

    if (!edgeSafe(curr_data->x, curr_data->y, mx, my)) {continue;}
    g_cost = curr_data->g + getEuclideanCost(curr_data->x, curr_data->y, mx, my) +
      getTraversalCost(mx, my);

    m_id = getIndex(mx, my);

    if (m_id == nullptr) {
      addToNodesData(index_generated_);
      m_id = &nodes_data_[index_generated_];
      addIndex(mx, my, m_id);
      index_generated_++;
    }

    exp_node = m_id;

    h_cost = getHCost(mx, my);
    cal_cost = g_cost + h_cost;
    if (exp_node->f > cal_cost) {
      exp_node->g = g_cost;
      exp_node->h = h_cost;
      exp_node->f = cal_cost;
      exp_node->parent_id = curr_data;
      exp_node->x = mx;
      exp_node->y = my;
      exp_node->is_in_queue = true;
      // Reinsert after improvement; stale entries are skipped on pop.
      queue_.push({m_id, cal_cost});
    }
  }
}

bool ThetaStar::edgeSafe(int ax, int ay, int bx, int by) const
{
  if (!pose_safety_) {return true;}
  if (budgetExpired()) {return false;}
  if (ax == bx && ay == by) {return true;}
  coordsW a{}, b{};
  costmap_->mapToWorld(ax, ay, a.x, a.y);
  costmap_->mapToWorld(bx, by, b.x, b.y);
  if (ax == src_.x && ay == src_.y) {a = start_world_;}
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double heading = std::atan2(dy, dx);
  const int samples = std::max(1, static_cast<int>(std::ceil(
    std::hypot(dx, dy) / (costmap_->getResolution() * .5))));
  unsigned int px = 0, py = 0;
  for (int i = 0; i <= samples; ++i) {
    if (budgetExpired()) {return false;}
    const double t = static_cast<double>(i) / samples;
    const double x = a.x + t * dx, y = a.y + t * dy;
    unsigned int mx, my;
    if (!costmap_->worldToMap(x, y, mx, my) || !isSafe(mx, my) ||
      (i && mx != px && my != py && (!isSafe(px, my) || !isSafe(mx, py))) ||
      !pose_safety_(x, y, heading))
    {return false;}
    px = mx; py = my;
  }
  return true;
}

void ThetaStar::backtrace(std::vector<coordsW> & raw_points, const tree_node * curr_n) const
{
  raw_points.clear();
  std::vector<coordsW> path_rev;
  while (curr_n != nullptr) {
    // Every parent must belong to the finite search tree. Bound traversal
    // so a corrupted parent cycle cannot stall the control thread.
    if (path_rev.size() >= static_cast<std::size_t>(index_generated_)) {
      return;
    }
    coordsW world{};
    costmap_->mapToWorld(curr_n->x, curr_n->y, world.x, world.y);
    path_rev.push_back(world);
    if (curr_n->parent_id == curr_n) {
      if (curr_n->x != src_.x || curr_n->y != src_.y) {
        return;
      }
      raw_points.assign(path_rev.rbegin(), path_rev.rend());
      return;
    }
    curr_n = curr_n->parent_id;
  }
}

bool ThetaStar::losCheck(
  const int & x0, const int & y0, const int & x1, const int & y1,
  double & sl_cost) const
{
  sl_cost = 0;

  // Bresenham's corner cases can miss a lethal cell crossed by a shortcut.
  // Sample the centre-to-centre segment and reject diagonal corner cutting.
  const int samples = std::max(1, 4 * std::max(std::abs(x1 - x0), std::abs(y1 - y0)));
  int previous_x = x0;
  int previous_y = y0;
  for (int i = 0; i <= samples; ++i) {
    if (budgetExpired()) {return false;}
    const double t = static_cast<double>(i) / samples;
    const int x = static_cast<int>(std::floor(x0 + t * (x1 - x0) + 0.5));
    const int y = static_cast<int>(std::floor(y0 + t * (y1 - y0) + 0.5));
    if (!withinLimits(x, y) || !isSafe(x, y)) {
      return false;
    }
    if (x != previous_x && y != previous_y &&
      (!isSafe(previous_x, y) || !isSafe(x, previous_y)))
    {
      return false;
    }
    previous_x = x;
    previous_y = y;
  }

  int cx, cy;
  int dy = abs(y1 - y0), dx = abs(x1 - x0), f = 0;
  int sx, sy;
  sx = x1 > x0 ? 1 : -1;
  sy = y1 > y0 ? 1 : -1;

  int u_x = (sx - 1) / 2;
  int u_y = (sy - 1) / 2;
  cx = x0;
  cy = y0;

  if (dx >= dy) {
    while (cx != x1) {
      f += dy;
      if (f >= dx) {
        if (!isSafe(cx + u_x, cy + u_y, sl_cost)) {
          return false;
        }
        cy += sy;
        f -= dx;
      }
      if (f != 0 && !isSafe(cx + u_x, cy + u_y, sl_cost)) {
        return false;
      }
      if (dy == 0 && !isSafe(cx + u_x, cy, sl_cost) && !isSafe(cx + u_x, cy - 1, sl_cost)) {
        return false;
      }
      cx += sx;
    }
  } else {
    while (cy != y1) {
      f = f + dx;
      if (f >= dy) {
        if (!isSafe(cx + u_x, cy + u_y, sl_cost)) {
          return false;
        }
        cx += sx;
        f -= dy;
      }
      if (f != 0 && !isSafe(cx + u_x, cy + u_y, sl_cost)) {
        return false;
      }
      if (dx == 0 && !isSafe(cx, cy + u_y, sl_cost) && !isSafe(cx - 1, cy + u_y, sl_cost)) {
        return false;
      }
      cy += sy;
    }
  }
  return true;
}

void ThetaStar::resetContainers()
{
  index_generated_ = 0;
  const auto width = costmap_->getSizeInCellsX();
  const auto height = costmap_->getSizeInCellsY();
  const auto limit = static_cast<unsigned int>(std::numeric_limits<int>::max());
  if (width == 0 || height == 0 || width > limit / height) {
    throw std::length_error("ThetaStar costmap dimensions exceed index capacity");
  }
  const size_t cells = static_cast<size_t>(width) * height;
  size_x_ = static_cast<int>(width);
  size_y_ = static_cast<int>(height);
  // Clear the entire active index; reserve before taking any node addresses.
  node_position_.assign(cells, nullptr);
  nodes_data_.clear();
  nodes_data_.reserve(cells);
}

void ThetaStar::initializePosn(int size_inc)
{
  // Retain the helper for source compatibility; resetContainers now handles resizing.
  std::fill(node_position_.begin(), node_position_.end(), nullptr);
  if (size_inc > 0) {
    node_position_.insert(node_position_.end(), static_cast<size_t>(size_inc), nullptr);
  }
}
}  //  namespace theta_star