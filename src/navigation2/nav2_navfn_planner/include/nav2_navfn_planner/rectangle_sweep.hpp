// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nav2_navfn_planner
{
namespace sweep
{
struct Pose {double x, y, yaw;};
struct Grid
{
  const unsigned char * data;
  int width, height;
  double ox, oy, res;
  bool allow_unknown;
};
struct Hit
{
  Pose pose{};
  int x{-1}, y{-1};
  const char * reason{"invalid_input"};
};

// SAT against closed squares. The extra margin encloses every point of the
// moving rectangle over a subinterval, including the rotating corners.
inline bool clear(
  const Grid & g, Pose p, double a, double b, double margin, Hit & hit)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const double u = std::abs(c), v = std::abs(s), h = g.res * .5;
  const double rx = u*a + v*b + margin, ry = v*a + u*b + margin;
  const double x = p.x - g.ox, y = p.y - g.oy;
  if (x < rx || y < ry || x + rx > g.width*g.res || y + ry > g.height*g.res) {
    hit = {p, -1, -1, "outside_map"};
    return false;
  }
  const int x0 = std::max(0, int((x-rx)/g.res)-1);
  const int y0 = std::max(0, int((y-ry)/g.res)-1);
  const int x1 = std::min(g.width-1, int((x+rx)/g.res));
  const int y1 = std::min(g.height-1, int((y+ry)/g.res));
  const double pad = h*(u+v) + margin;
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      const auto cost = g.data[static_cast<size_t>(j)*g.width + i];
      // 253 already includes the inscribed radius. Do not pad twice.
      if (cost != 254 && (cost != 255 || g.allow_unknown)) {continue;}
      const double dx = (i+.5)*g.res-x, dy = (j+.5)*g.res-y;
      if (std::abs(dx) <= rx+h && std::abs(dy) <= ry+h &&
        std::abs(c*dx+s*dy) <= a+pad && std::abs(-s*dx+c*dy) <= b+pad)
      {
        hit = {p, i, j, cost == 254 ? "lethal" : "unknown"};
        return false;
      }
    }
  }
  return true;
}

inline bool segment(
  const Grid & g, Pose p, Pose q, double a, double b, Hit & hit, int depth = 0)
{
  const double angle = std::remainder(q.yaw-p.yaw, 2.*std::acos(-1.));
  const Pose mid{(p.x+q.x)*.5, (p.y+q.y)*.5, p.yaw+.5*angle};
  const double bound = .5*(std::hypot(q.x-p.x,q.y-p.y) + std::hypot(a,b)*std::abs(angle));
  if (!std::isfinite(bound) || !std::isfinite(mid.x) || !std::isfinite(mid.y)) {return false;}
  if (bound <= g.res*.25) {
    if (clear(g,mid,a,b,bound,hit)) {return true;}
    if (bound <= .0005 || !clear(g,mid,a,b,0.,hit)) {return false;}
  }
  if (depth >= 24) {hit = {mid,-1,-1,"subdivision_limit"}; return false;}
  return segment(g,p,mid,a,b,hit,depth+1) && segment(g,mid,q,a,b,hit,depth+1);
}

// Materialize the same pose sequence that the legacy NavFn footprint check
// inferred: actual start, tangent headings (including start and end), actual
// terminal yaw. A short chord avoids headings from grid-rounding artefacts.
// Keep the endpoint rotations explicit so consumers do not invent a different
// swept motion by interpolating only the endpoint orientations.
inline std::vector<Pose> tangentPath(const std::vector<Pose> & path, double res)
{
  if (path.empty() || !(res > 0.) || !std::isfinite(res)) {return {};}
  for (const auto & p : path) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {return {};}
  }
  std::vector<Pose> oriented;
  oriented.reserve(path.size()+2);
  oriented.push_back(path.front());
  for (size_t i = 0; i < path.size(); ++i) {
    size_t lo = i, hi = i;
    const auto near = [&](size_t k) {
        return std::hypot(path[k].x-path[i].x,path[k].y-path[i].y) < 2.*res;
      };
    while (lo > 0 && near(lo)) {--lo;}
    while (hi+1 < path.size() && near(hi)) {++hi;}
    const double dx = path[hi].x-path[lo].x, dy = path[hi].y-path[lo].y;
    Pose next = path[i];
    next.yaw = std::hypot(dx,dy) > 1e-8 ? std::atan2(dy,dx) : oriented.back().yaw;
    oriented.push_back(next);
  }
  oriented.push_back(path.back());
  return oriented;
}

// Validate the actual emitted orientations without overriding any of them.
inline bool checkOriented(
  const Grid & g, const std::vector<Pose> & path, double a, double b, Hit & hit)
{
  if (!g.data || g.width < 1 || g.height < 1 || !(g.res > 0.) || !std::isfinite(g.res) ||
    !std::isfinite(g.ox) || !std::isfinite(g.oy) || path.empty() ||
    !(a > 0.) || !(b > 0.) || !std::isfinite(a+b)) {return false;}
  for (const auto & p : path) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {return false;}
  }
  if (!clear(g,path.front(),a,b,0.,hit)) {return false;}
  for (size_t i = 1; i < path.size(); ++i) {
    if (!segment(g,path[i-1],path[i],a,b,hit)) {return false;}
  }
  return true;
}

inline bool check(const Grid & g, const std::vector<Pose> & path, double a, double b, Hit & hit)
{
  return checkOriented(g,tangentPath(path,g.res),a,b,hit);
}
}  // namespace sweep
}  // namespace nav2_navfn_planner
