// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include "nav2_util/rectangle_sweep.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>

namespace nav2_omni_astar_planner::omni
{
namespace sweep = nav2_util::sweep;
using sweep::Grid;
using sweep::Pose;
using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846;

inline double angle(double a) {return std::remainder(a, 2. * pi);}

struct Options
{
  double min_translation_resolution{0.05}, min_rotation_resolution{pi/36.};
  int coarse_resolution_ratio{4};
  double transition_coefficient{1.0};
  double analytic_max_length{2.0};
  int angleBins() const
  {
    return static_cast<int>(std::llround(2.*pi/min_rotation_resolution));
  }
  double cost_weight{2.}, rotate_weight{0.5}, lateral_weight{0.5}, reverse_weight{0.1};
  double tolerance{0.25}, max_seconds{1.};
  int max_expansions{200000};
  bool require_goal_heading{false};
  bool valid() const
  {
    return std::isfinite(min_translation_resolution) && min_translation_resolution >= .005 &&
      min_translation_resolution <= 1. &&
      std::isfinite(min_rotation_resolution) && min_rotation_resolution >= pi/180. &&
      min_rotation_resolution <= pi/2. &&
      std::abs(angleBins()*min_rotation_resolution-2.*pi)<1e-6 &&
      coarse_resolution_ratio >= 1 && coarse_resolution_ratio <= 16 &&
      angleBins()%coarse_resolution_ratio == 0 && angleBins()/coarse_resolution_ratio >= 4 &&
      std::isfinite(transition_coefficient) && transition_coefficient >= 0. &&
      std::isfinite(analytic_max_length) && analytic_max_length >= 0. &&
      analytic_max_length <= 100. &&
      max_expansions > 0 &&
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
  int expanded{0}, coarse_expanded{0}, fine_expanded{0};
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

// Exact Euclidean distance to occupied CELL CENTRES, then subtract the
// cell half diagonal and the lookup offset to obtain a conservative lower
// bound on distance to occupied SQUARES. Map edges also constrain clearance.
class DistanceField
{
public:
  template<class Expired>
  bool build(const Grid & g, Expired expired)
  {
    grid_ = g;
    const auto n=static_cast<std::size_t>(g.width)*g.height;
    squared_.resize(n);
    const int extent=std::max(g.width,g.height);
    std::vector<double> input(extent), output(extent), cuts(static_cast<std::size_t>(extent)+1);
    std::vector<int> sites(extent);
    for (int y=0;y<g.height;++y) {
      if (expired()) {return false;}
      for (int x=0;x<g.width;++x) {
        input[x]=occupied(g,x,y) ? 0. : std::numeric_limits<double>::infinity();
      }
      transform(input,output,sites,cuts,g.width);
      std::copy_n(output.begin(),g.width,squared_.begin()+static_cast<std::size_t>(y)*g.width);
    }
    for (int x=0;x<g.width;++x) {
      if (expired()) {return false;}
      for (int y=0;y<g.height;++y) {input[y]=squared_[static_cast<std::size_t>(y)*g.width+x];}
      transform(input,output,sites,cuts,g.height);
      for (int y=0;y<g.height;++y) {squared_[static_cast<std::size_t>(y)*g.width+x]=output[y];}
    }
    return true;
  }

  double clearance(Pose p) const
  {
    int x,y;
    if (!cell(grid_,p,x,y)) {return 0.;}
    const double px=p.x-grid_.ox, py=p.y-grid_.oy;
    const double d=std::sqrt(squared_[static_cast<std::size_t>(y)*grid_.width+x])*grid_.res -
      grid_.res/std::sqrt(2.) - std::hypot(px-(x+.5)*grid_.res,py-(y+.5)*grid_.res);
    return std::max(0.,std::min({d,px,py,grid_.width*grid_.res-px,grid_.height*grid_.res-py}));
  }

  bool provesFree(Pose p, Pose q, double radius) const
  {
    const Pose mid{(p.x+q.x)*.5,(p.y+q.y)*.5,0.};
    return clearance(mid)>radius+.5*std::hypot(q.x-p.x,q.y-p.y)+1e-9;
  }

private:
  // Lower envelope of parabolas f[i]+(x-i)^2; skip infinite sites.
  static void transform(const std::vector<double> & f,std::vector<double> & out,
    std::vector<int> & sites,std::vector<double> & cuts,int n)
  {
    int k=-1;
    for (int q=0;q<n;++q) {
      if (!std::isfinite(f[q])) {continue;}
      double s=-std::numeric_limits<double>::infinity();
      while (k>=0) {
        const int v=sites[k];
        s=(f[q]-f[v]+static_cast<double>(q)*q-static_cast<double>(v)*v)/(2.*(q-v));
        if (s>cuts[k]) {break;}
        --k;
      }
      ++k; sites[k]=q; cuts[k]=k==0 ? -std::numeric_limits<double>::infinity() : s;
    }
    if (k<0) {std::fill_n(out.begin(),n,std::numeric_limits<double>::infinity());return;}
    cuts[k+1]=std::numeric_limits<double>::infinity();
    k=0;
    for (int q=0;q<n;++q) {
      while (cuts[k+1]<q) {++k;}
      const double d=static_cast<double>(q)-sites[k];
      out[q]=d*d+f[sites[k]];
    }
  }
  Grid grid_{};
  std::vector<double> squared_;
};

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
    std::hypot(a,b)/g.res > 100.)
  {return result;}
  int sx, sy, gx, gy;
  sweep::Hit hit;
  if (!cell(g,start,sx,sy) || !cell(g,goal,gx,gy) || !sweep::clear(g,start,a,b,0.,hit)) {
    result.reason = "invalid_start_or_goal"; return result;
  }
  start.yaw = angle(start.yaw); goal.yaw = angle(goal.yaw);
  const int bins=opt.angleBins(), ratio=opt.coarse_resolution_ratio;
  const double step=2.*pi/bins, fine=opt.min_translation_resolution, coarse=fine*ratio;
  const double fw=std::ceil(g.width*g.res/fine), fh=std::ceil(g.height*g.res/fine);
  if (!(fw>0. && fh>0. && fw<std::numeric_limits<int>::max()/2. &&
    fh<std::numeric_limits<int>::max()/2. &&
    fw*fh*bins<static_cast<double>(std::numeric_limits<std::uint64_t>::max()/2)))
  {return result;}
  const int width=static_cast<int>(fw), height=static_cast<int>(fh);
  const double radius=std::hypot(a,b);
  DistanceField field;
  if (!field.build(g,expired)) {result.reason="timeout";return result;}
  const double transition=radius+opt.transition_coefficient*std::sqrt(2.)*coarse;
  const auto near=[&](Pose p) {
      return field.clearance(p)<=transition || std::hypot(p.x-goal.x,p.y-goal.y)<=2.*coarse;
    };
  const auto endpoint = [&](Pose p) {
      return Pose{goal.x, goal.y, opt.require_goal_heading ? goal.yaw : p.yaw};
    };
  const auto distance = [&](Pose p) {return std::hypot(p.x-goal.x,p.y-goal.y);};
  const auto legal = [&](Pose p, Pose q) {
      return field.provesFree(p,q,radius) || sweep::segment(g,p,q,a,b,hit);
    };
  const auto edgeCost = [&](Pose p, Pose q) {
      const double dx=q.x-p.x, dy=q.y-p.y;
      const double local_x=std::cos(p.yaw)*dx+std::sin(p.yaw)*dy;
      const double local_y=-std::sin(p.yaw)*dx+std::cos(p.yaw)*dy;
      const double base=std::hypot(dx,dy)+opt.rotate_weight*std::abs(angle(q.yaw-p.yaw))+
        opt.lateral_weight*std::abs(local_y)+opt.reverse_weight*std::max(0.,-local_x);
      // Same quadrature for coarse, fine and analytic segments; never price a
      // long chord from just its endpoints and midpoint.
      const double count=std::ceil(std::hypot(dx,dy)/(.5*g.res));
      if (!std::isfinite(count) || count>1000000.) {return std::numeric_limits<double>::infinity();}
      const int samples=std::max(1,static_cast<int>(count));
      double sum=0.;
      for (int i=0;i<samples;++i) {
        const double t=(i+.5)/samples;
        sum+=softCost(g,{p.x+t*dx,p.y+t*dy,p.yaw});
      }
      return base*(1.+opt.cost_weight*sum/samples);
    };
  // Exact endpoints are connected by short, collision-checked bridges.
  if (distance(start) <= g.res && legal(start,endpoint(start))) {
    const double cost=edgeCost(start,endpoint(start));
    if (std::isfinite(cost)) {
      result.path={start,endpoint(start)}; result.reason="exact";
      result.cost=cost; return result;
    }
  }
  using Key = std::uint64_t;
  constexpr Key none = std::numeric_limits<Key>::max();
  const auto key = [&](int x,int y,int k) {
      return (static_cast<Key>(y)*width+x)*bins+k;
    };
  const auto pose = [&](Key id) {
      const int k=id%bins; id/=bins;
      return Pose{g.ox+(id%width)*fine,g.oy+(id/width)*fine,angle(k*step)};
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
      if (!std::isfinite(cost)) {return;}
      auto it=seen.find(id);
      if (it!=seen.end() && cost>=it->second.g) {return;}
      seen[id]={cost,parent};
      open.push({cost+heuristic(pose(id)),cost,id});
    };
  // Seed the common lattice with checked bridges; a start at a fractional
  // position is never silently snapped. In open space seed aligned states only.
  const auto seed=[&](int stride) {
      const int sk=static_cast<int>(std::llround(start.yaw/(step*stride)));
      const int ix=static_cast<int>(std::llround((start.x-g.ox)/(fine*stride)));
      const int iy=static_cast<int>(std::llround((start.y-g.oy)/(fine*stride)));
      for (int dk=-1;dk<=1;++dk) {
        const int k=((sk+dk)*stride+bins)%bins;
        for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
          if (expired()) {return;}
          const int x=(ix+dx)*stride,y=(iy+dy)*stride;
          if (x<0 || y<0 || x>=width || y>=height) {continue;}
          const Key id=key(x,y,k);
          const Pose p=pose(id);
          int mx,my;
          if (cell(g,p,mx,my) && !occupied(g,mx,my) && legal(start,p)) {
            push(id,edgeCost(start,p),none);
          }
        }
      }
    };
  seed(ratio);
  if (ratio>1 && near(start)) {seed(1);}
  Key best=none, exact=none;
  double best_dist=std::numeric_limits<double>::infinity(), exact_cost=best_dist;
  bool direct=false;
  if (!expired() && distance(start)<=opt.analytic_max_length && legal(start,endpoint(start))) {
    exact_cost=edgeCost(start,endpoint(start));
    direct=std::isfinite(exact_cost);
  }
  while (!open.empty() && result.expanded<opt.max_expansions && !expired()) {
    const Entry e=open.top(); open.pop();
    if (e.g!=seen.at(e.id).g) {continue;}
    if (e.f>=exact_cost) {break;}
    ++result.expanded;
    const Pose p=pose(e.id);
    const double d=distance(p);
    if (d<=std::max(1.5*coarse,opt.analytic_max_length) && legal(p,endpoint(p))) {
      const double candidate=e.g+edgeCost(p,endpoint(p));
      if (candidate<exact_cost) {exact=e.id;exact_cost=candidate;direct=false;}
    }
    if (d<=opt.tolerance && d<best_dist &&
      (!opt.require_goal_heading || std::abs(angle(p.yaw-goal.yaw))<=step*.5) &&
      legal(p,{p.x,p.y,opt.require_goal_heading ? goal.yaw : p.yaw}))
    {best=e.id;best_dist=d;}
    const int k=e.id%bins;
    const Key xy=e.id/bins;
    const int x=xy%width,y=xy/width;
    const bool aligned=x%ratio==0 && y%ratio==0 && k%ratio==0;
    // Coarse edges remain available in the transition band. Fine states can
    // move back to the coarse lattice by real, checked motion, never rounding.
    const bool near_obstacle_or_goal=near(p);
    const bool refine=ratio>1 && (!aligned || near_obstacle_or_goal);
    const auto offset=[&](int i) {const int r=i%ratio;return std::min(r,ratio-r);};
    const int misalignment=offset(x)+offset(y)+offset(k);
    if (refine) {++result.fine_expanded;} else {++result.coarse_expanded;}
    for (const int stride : {ratio,1}) {
      if (stride==1 && ratio>1 && !refine) {continue;}
      if (stride==ratio && !aligned) {continue;}
      for (const auto m:moves()) {
        if (expired()) {break;}
        const int nx=x+stride*m.dx,ny=y+stride*m.dy,nk=(k+stride*m.dk+bins)%bins;
        if (nx<0 || ny<0 || nx>=width || ny>=height) {continue;}
        // In open space an unaligned fine state may only take steps toward
        // alignment, preventing fine search from spreading across the map.
        if (stride==1 && ratio>1 && !near_obstacle_or_goal &&
          offset(nx)+offset(ny)+offset(nk)>=misalignment) {continue;}
        const Key id=key(nx,ny,nk);
        const Pose q=pose(id);
        int mx,my;
        if (!cell(g,q,mx,my) || occupied(g,mx,my)) {continue;}
        const double cost=e.g+edgeCost(p,q);
        const auto old=seen.find(id);
        if (old!=seen.end() && cost>=old->second.g) {continue;}
        if (legal(p,q)) {push(id,cost,e.id);}
      }
      if (ratio==1) {break;}
    }
  }
  const Key chosen=direct ? none : (exact!=none ? exact : best);
  if (chosen==none && !direct) {
    result.reason=expired() ? "timeout" :
      (result.expanded>=opt.max_expansions ? "expansion_limit" : "no_path");
    return result;
  }
  for (Key id=chosen;id!=none;id=seen.at(id).parent) {result.path.push_back(pose(id));}
  result.path.push_back(start);
  std::reverse(result.path.begin(),result.path.end());
  const Pose p=result.path.back();
  const Pose end=(direct || exact!=none) ? endpoint(p) :
    Pose{p.x,p.y,opt.require_goal_heading ? goal.yaw : p.yaw};
  const int count=std::max(1,static_cast<int>(std::ceil(std::hypot(end.x-p.x,end.y-p.y)/coarse)));
  for (int i=1;i<=count;++i) {
    const double t=static_cast<double>(i)/count;
    result.path.push_back({p.x+t*(end.x-p.x),p.y+t*(end.y-p.y),
      angle(p.yaw+t*angle(end.yaw-p.yaw))});
  }
  result.path.erase(std::unique(result.path.begin(),result.path.end(),[](Pose l, Pose r) {
      return std::hypot(l.x-r.x,l.y-r.y)<1e-9 && std::abs(angle(l.yaw-r.yaw))<1e-9;
    }),result.path.end());
  if (!validPath(g,result.path,a,b)) {
    result.path.clear();result.reason="final_sweep_failed";return result;
  }
  result.reason=(direct || exact!=none) ? "exact" : "within_tolerance";
  result.cost=(direct ? 0. : seen.at(chosen).g)+edgeCost(p,result.path.back());
  return result;
}
}  // namespace nav2_omni_astar_planner::omni
