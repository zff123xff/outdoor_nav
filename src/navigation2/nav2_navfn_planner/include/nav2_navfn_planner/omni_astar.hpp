// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include "nav2_navfn_planner/rectangle_sweep.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>

namespace nav2_navfn_planner::omni
{
using sweep::Grid;
using sweep::Pose;
using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846;

inline double angle(double a) {return std::remainder(a, 2. * pi);}

struct Options
{
  int angle_bins{36};
  double cost_weight{2.}, rotate_weight{0.5}, lateral_weight{0.5}, reverse_weight{0.1};
  double tolerance{0.25}, max_seconds{1.};
  int max_expansions{200000};
  bool require_goal_heading{false};
  bool valid() const
  {
    return angle_bins >= 4 && angle_bins <= 360 && max_expansions > 0 &&
      std::isfinite(cost_weight) && cost_weight >= 0. &&
      std::isfinite(rotate_weight) && rotate_weight > 0. &&
      std::isfinite(lateral_weight) && lateral_weight >= 0. &&
      std::isfinite(reverse_weight) && reverse_weight >= 0. &&
      std::isfinite(tolerance) && tolerance >= 0. &&
      std::isfinite(max_seconds) && max_seconds > 0.;
  }
};

struct Result
{
  std::vector<Pose> path;
  int expanded{0};
  const char * reason{"invalid_input"};
  double cost{0.};
};

inline bool finite(Pose p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

inline bool occupied(const Grid & g, int x, int y)
{
  if (x < 0 || y < 0 || x >= g.width || y >= g.height) {return true;}
  const auto c = g.data[static_cast<std::size_t>(y) * g.width + x];
  return c == 254 || (c == 255 && !g.allow_unknown);
}

inline bool cell(const Grid & g, Pose p, int & x, int & y)
{
  const double fx = (p.x - g.ox) / g.res, fy = (p.y - g.oy) / g.res;
  if (!(fx >= 0. && fx < g.width && fy >= 0. && fy < g.height)) {return false;}
  x = static_cast<int>(fx); y = static_cast<int>(fy);
  return true;
}

inline double softCost(const Grid & g, Pose p)
{
  int x, y;
  if (!cell(g, p, x, y)) {return 1.;}
  const auto c = g.data[static_cast<std::size_t>(y) * g.width + x];
  return c == 255 && g.allow_unknown ? 0. : std::min(253, static_cast<int>(c)) / 253.;
}

inline bool validPath(const Grid & g, const std::vector<Pose> & path, double a, double b)
{
  if (path.empty()) {return false;}
  sweep::Hit hit;
  if (!sweep::clear(g, path.front(), a, b, 0., hit)) {return false;}
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (!finite(path[i]) || !sweep::segment(g, path[i-1], path[i], a, b, hit)) {return false;}
  }
  return true;
}

struct Move {int dx, dy, dk;};
inline const std::array<Move, 10> & moves()
{
  static const std::array<Move, 10> value{{
    {1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{1,1,0},{-1,1,0},{1,-1,0},{-1,-1,0},
    {0,0,1},{0,0,-1}}};
  return value;
}

// Precompute conservative swept cell offsets for each heading and primitive.
// An empty mask in the map proves the whole sweep free. If any cells are
// occupied, the existing adaptive SAT sweep resolves near-boundary cases.
using Mask = std::vector<std::pair<int,int>>;
inline Mask makeMask(double a, double b, double r, double yaw, Move m, double step)
{
  const double turn = m.dk * step;
  const double travel = r * std::hypot(m.dx, m.dy) + std::hypot(a,b) * std::abs(turn);
  const int samples = std::max(1, static_cast<int>(std::ceil(travel / (r * .5))));
  const double margin = travel / (2. * samples);
  const int extent = static_cast<int>(std::ceil((std::hypot(a,b) + margin) / r)) + 2;
  Mask mask;
  for (int y = -extent; y <= extent; ++y) {
    for (int x = -extent; x <= extent; ++x) {
      for (int i = 0; i < samples; ++i) {
        const double t = (i + .5) / samples, theta = yaw + t * turn;
        const double c = std::cos(theta), s = std::sin(theta);
        const double u = std::abs(c), v = std::abs(s), h = .5 * r;
        const double dx = (x - t*m.dx) * r, dy = (y - t*m.dy) * r;
        const double pad = h * (u+v) + margin + 1e-10;
        if (std::abs(dx) <= u*a+v*b+margin+h+1e-10 &&
          std::abs(dy) <= v*a+u*b+margin+h+1e-10 &&
          std::abs(c*dx+s*dy) <= a+pad && std::abs(-s*dx+c*dy) <= b+pad)
        {
          mask.emplace_back(x,y);
          break;
        }
      }
    }
  }
  return mask;
}

inline Result plan(const Grid & g, Pose start, Pose goal, double a, double b, const Options & opt)
{
  Result result;
  const auto began = Clock::now();
  const auto expired = [&] {
      return std::chrono::duration<double>(Clock::now()-began).count() >= opt.max_seconds;
    };
  if (!g.data || g.width <= 0 || g.height <= 0 || !std::isfinite(g.res) || g.res <= 0. ||
    !std::isfinite(g.ox) || !std::isfinite(g.oy) || !finite(start) || !finite(goal) ||
    !std::isfinite(a+b) || a <= 0. || b <= 0. || !opt.valid() ||
    std::hypot(a,b)/g.res > 100. ||
    static_cast<std::uint64_t>(g.width)*g.height >
      std::numeric_limits<std::uint64_t>::max()/opt.angle_bins)
  {return result;}
  int sx, sy, gx, gy;
  sweep::Hit hit;
  if (!cell(g,start,sx,sy) || !cell(g,goal,gx,gy) || !sweep::clear(g,start,a,b,0.,hit)) {
    result.reason = "invalid_start_or_goal"; return result;
  }
  start.yaw = angle(start.yaw); goal.yaw = angle(goal.yaw);
  const double step = 2.*pi/opt.angle_bins;
  const auto endpoint = [&](Pose p) {
      return Pose{goal.x, goal.y, opt.require_goal_heading ? goal.yaw : p.yaw};
    };
  const auto distance = [&](Pose p) {return std::hypot(p.x-goal.x,p.y-goal.y);};
  const auto legal = [&](Pose p, Pose q) {return sweep::segment(g,p,q,a,b,hit);};
  const auto edgeCost = [&](Pose p, Pose q) {
      const double dx=q.x-p.x, dy=q.y-p.y;
      const double local_x=std::cos(p.yaw)*dx+std::sin(p.yaw)*dy;
      const double local_y=-std::sin(p.yaw)*dx+std::cos(p.yaw)*dy;
      const double base=std::hypot(dx,dy)+opt.rotate_weight*std::abs(angle(q.yaw-p.yaw))+
        opt.lateral_weight*std::abs(local_y)+opt.reverse_weight*std::max(0.,-local_x);
      const Pose mid{(p.x+q.x)*.5,(p.y+q.y)*.5,p.yaw};
      return base*(1.+opt.cost_weight*(softCost(g,p)+2.*softCost(g,mid)+softCost(g,q))*.25);
    };
  // Exact endpoints are connected by short, collision-checked bridges.
  if (distance(start) <= g.res && legal(start,endpoint(start))) {
    result.path={start,endpoint(start)}; result.reason="exact";
    result.cost=edgeCost(start,endpoint(start)); return result;
  }
  using Key = std::uint64_t;
  constexpr Key none = std::numeric_limits<Key>::max();
  const auto key = [&](int x,int y,int k) {
      return (static_cast<Key>(y)*g.width+x)*opt.angle_bins+k;
    };
  const auto pose = [&](Key id) {
      const int k=id%opt.angle_bins; id/=opt.angle_bins;
      return Pose{g.ox+(id%g.width+.5)*g.res,g.oy+(id/g.width+.5)*g.res,angle(k*step)};
    };
  const auto heuristic = [&](Pose p) {
      return distance(p)+(opt.require_goal_heading ?
        opt.rotate_weight*std::abs(angle(p.yaw-goal.yaw)) : 0.);
    };
  struct Node {double g; Key parent;};
  struct Entry {double f,g; Key id;};
  struct Greater {bool operator()(const Entry & l,const Entry & r) const {
      return l.f != r.f ? l.f > r.f : (l.g != r.g ? l.g < r.g : l.id > r.id);
    }};
  std::priority_queue<Entry,std::vector<Entry>,Greater> open;
  std::unordered_map<Key,Node> seen;
  const auto push = [&](Key id,double cost,Key parent) {
      auto it=seen.find(id);
      if (it!=seen.end() && cost>=it->second.g) {return;}
      seen[id]={cost,parent};
      open.push({cost+heuristic(pose(id)),cost,id});
    };
  const int sk=static_cast<int>(std::llround(start.yaw/step));
  for (int dk=-1;dk<=1;++dk) {
    const int k=(sk+dk+opt.angle_bins)%opt.angle_bins;
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
      if (occupied(g,sx+dx,sy+dy)) {continue;}
      const Key id=key(sx+dx,sy+dy,k);
      const Pose p=pose(id);
      if (legal(start,p)) {push(id,edgeCost(start,p),none);}
    }
  }

  // Build masks lazily; each heading/primitive is computed at most once.
  std::vector<std::array<Mask,10>> masks(opt.angle_bins);
  std::vector<std::array<bool,10>> built(opt.angle_bins);
  Key best=none, exact=none;
  double best_dist=std::numeric_limits<double>::infinity(), exact_cost=best_dist;
  while (!open.empty() && result.expanded<opt.max_expansions && !expired()) {
    const Entry e=open.top(); open.pop();
    if (e.g!=seen.at(e.id).g) {continue;}
    if (e.f>=exact_cost) {break;}
    ++result.expanded;
    const Pose p=pose(e.id);
    const double d=distance(p);
    if (d<=g.res*1.5 && legal(p,endpoint(p))) {
      const double candidate=e.g+edgeCost(p,endpoint(p));
      if (candidate<exact_cost) {exact=e.id;exact_cost=candidate;}
    }
    if (d<=opt.tolerance && d<best_dist &&
      (!opt.require_goal_heading || std::abs(angle(p.yaw-goal.yaw))<=step*.5) &&
      legal(p,{p.x,p.y,opt.require_goal_heading ? goal.yaw : p.yaw}))
    {best=e.id;best_dist=d;}
    const int k=e.id%opt.angle_bins;
    const Key xy=e.id/opt.angle_bins;
    const int x=xy%g.width,y=xy/g.width;
    for (std::size_t i=0;i<moves().size();++i) {
      if (expired()) {break;}
      const Move m=moves()[i];
      const int nx=x+m.dx,ny=y+m.dy,nk=(k+m.dk+opt.angle_bins)%opt.angle_bins;
      if (occupied(g,nx,ny)) {continue;}
      const Key id=key(nx,ny,nk);
      const Pose q=pose(id);
      const double cost=e.g+edgeCost(p,q);
      const auto old=seen.find(id);
      if (old!=seen.end() && cost>=old->second.g) {continue;}
      auto & mask=masks[k][i];
      if (!built[k][i]) {
        mask=makeMask(a,b,g.res,k*step,m,step);
        built[k][i]=true;
      }
      bool free=true;
      for (const auto & offset:mask) {
        if (occupied(g,x+offset.first,y+offset.second)) {free=false;break;}
      }
      if (free || legal(p,q)) {push(id,cost,e.id);}
    }
  }
  const Key chosen=exact!=none ? exact : best;
  if (chosen==none) {
    result.reason=expired() ? "timeout" :
      (result.expanded>=opt.max_expansions ? "expansion_limit" : "no_path");
    return result;
  }
  for (Key id=chosen;id!=none;id=seen.at(id).parent) {result.path.push_back(pose(id));}
  result.path.push_back(start);
  std::reverse(result.path.begin(),result.path.end());
  const Pose p=result.path.back();
  result.path.push_back(exact!=none ? endpoint(p) :
    Pose{p.x,p.y,opt.require_goal_heading ? goal.yaw : p.yaw});
  result.path.erase(std::unique(result.path.begin(),result.path.end(),[](Pose l, Pose r) {
      return std::hypot(l.x-r.x,l.y-r.y)<1e-9 && std::abs(angle(l.yaw-r.yaw))<1e-9;
    }),result.path.end());
  if (!validPath(g,result.path,a,b)) {
    result.path.clear();result.reason="final_sweep_failed";return result;
  }
  result.reason=exact!=none ? "exact" : "within_tolerance";
  result.cost=seen.at(chosen).g+edgeCost(p,result.path.back());
  return result;
}
}  // namespace nav2_navfn_planner::omni
