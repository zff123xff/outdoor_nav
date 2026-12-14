#!/usr/bin/env python3
"""Apply a minimal ThetaStar fix to the supplied version of theta_star.cpp.
Usage: python3 fix_theta_star.py /path/to/theta_star.cpp
Refuses to modify a different source version; saves a .bak first.
"""
from pathlib import Path
import sys

OLD_GENERATE = '''bool ThetaStar::generatePath(std::vector<coordsW> & raw_path)
{
  if (!valid_start_goal_) {
    raw_path.clear();
    return false;
  }
  resetContainers();
  addToNodesData(index_generated_);
  double src_g_cost = getTraversalCost(src_.x, src_.y), src_h_cost = getHCost(src_.x, src_.y);
  nodes_data_[index_generated_] =
  {src_.x, src_.y, src_g_cost, src_h_cost, &nodes_data_[index_generated_], true,
    src_g_cost + src_h_cost};
  queue_.push({&nodes_data_[index_generated_]});
  addIndex(src_.x, src_.y, &nodes_data_[index_generated_]);
  tree_node * curr_data = &nodes_data_[index_generated_];
  index_generated_++;
  nodes_opened = 0;

  while (!queue_.empty()) {
    nodes_opened++;

    if (isGoal(*curr_data)) {
      break;
    }

    resetParent(curr_data);
    setNeighbors(curr_data);

    curr_data = queue_.top();
    queue_.pop();
  }

  if (queue_.empty()) {
    raw_path.clear();
    return false;
  }

  backtrace(raw_path, curr_data);
  if (!raw_path.empty()) {
    // Keep continuous world coordinates at the endpoints; grid-cell centers
    // are only the search representation and can offset the robot by half a cell.
    raw_path.front() = start_world_;
  }
  clearQueue();

  return true;
}'''
NEW_GENERATE = '''bool ThetaStar::generatePath(std::vector<coordsW> & raw_path)
{
  raw_path.clear();
  clearQueue();
  if (!valid_start_goal_) {
    return false;
  }
  resetContainers();
  addToNodesData(index_generated_);
  double src_g_cost = getTraversalCost(src_.x, src_.y), src_h_cost = getHCost(src_.x, src_.y);
  nodes_data_[index_generated_] =
  {src_.x, src_.y, src_g_cost, src_h_cost, &nodes_data_[index_generated_], true,
    src_g_cost + src_h_cost};
  queue_.push({&nodes_data_[index_generated_]});
  addIndex(src_.x, src_.y, &nodes_data_[index_generated_]);
  index_generated_++;
  nodes_opened = 0;

  // Pop exactly once per iteration. An empty queue after popping the goal
  // does not mean that the search failed.
  while (!queue_.empty()) {
    tree_node * curr_data = queue_.top();
    queue_.pop();
    nodes_opened++;
    resetParent(curr_data);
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
}'''
OLD_BACKTRACE = '''void ThetaStar::backtrace(std::vector<coordsW> & raw_points, const tree_node * curr_n) const
{
  std::vector<coordsW> path_rev;
  coordsW world{};
  do {
    costmap_->mapToWorld(curr_n->x, curr_n->y, world.x, world.y);
    path_rev.push_back(world);
    if (path_rev.size() > 1) {
      curr_n = curr_n->parent_id;
    }
  } while (curr_n->parent_id != curr_n);
  costmap_->mapToWorld(curr_n->x, curr_n->y, world.x, world.y);
  path_rev.push_back(world);

  raw_points.reserve(path_rev.size());
  for (int i = static_cast<int>(path_rev.size()) - 1; i >= 0; i--) {
    raw_points.push_back(path_rev[i]);
  }
}'''
NEW_BACKTRACE = '''void ThetaStar::backtrace(std::vector<coordsW> & raw_points, const tree_node * curr_n) const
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
}'''

def transform(s):
    for old in (OLD_GENERATE, OLD_BACKTRACE):
        if s.count(old) != 1:
            raise ValueError('Source does not match supplied version; no changes written.')
    return s.replace(OLD_GENERATE, NEW_GENERATE).replace(OLD_BACKTRACE, NEW_BACKTRACE)

if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    path = Path(sys.argv[1])
    old = path.read_text()
    try:
        new = transform(old)
    except ValueError as e:
        raise SystemExit(str(e))
    backup = path.with_name(path.name + '.bak')
    if backup.exists():
        raise SystemExit(f'Backup already exists: {backup}; no changes written.')
    backup.write_bytes(path.read_bytes())
    path.write_text(new)
    print(f'Updated {path}; backup: {backup}')
