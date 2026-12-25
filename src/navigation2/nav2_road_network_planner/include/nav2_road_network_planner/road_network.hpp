// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include "nav2_omni_astar_planner/omni_astar.hpp"
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

namespace nav2_road_network_planner::road
{
namespace omni = nav2_omni_astar_planner::omni;
using omni::Pose;
struct Edge {std::size_t from, to;};
struct GpsReference {double latitude, longitude, altitude;};
struct Graph
{
  std::vector<Pose> nodes;
  std::vector<Edge> edges;
  std::map<long long,GpsReference> gps_references;
};

inline Graph read(std::istream & input)
{
  Graph graph;
  std::map<long long, std::size_t> ids;
  std::set<long long> edge_ids;
  std::vector<std::pair<long long, long long>> endpoints;
  std::set<std::string> sections;
  std::string section, line;
  const auto id = [](const std::string & s) {
      std::size_t end;
      auto value = std::stoll(s, &end);
      if (end != s.size()) {throw std::runtime_error("Invalid net.yaml ID");}
      return value;
    };
  const auto coordinate = [](const std::string & s) {
      std::size_t end;
      auto value = std::stod(s, &end);
      if (end != s.size() || !std::isfinite(value)) {
        throw std::runtime_error("Invalid net.yaml coordinate");
      }
      return value;
    };
  while (std::getline(input, line)) {
    std::istringstream stream(line);
    std::vector<std::string> row;
    for (std::string word; stream >> word;) {row.push_back(word);}
    if (row.empty()) {continue;}
    if (row.size() == 1 && row[0].back() == ':') {
      section = row[0].substr(0, row[0].size() - 1);
      if ((section != "map" && section != "lla_mode" && section != "node" &&
        section != "edge" && section != "gps_reference") || !sections.insert(section).second)
      {throw std::runtime_error("Invalid net.yaml section: " + section);}
    } else if (section == "node") {
      if (row.size() != 9 || !ids.emplace(id(row[0]), graph.nodes.size()).second) {
        throw std::runtime_error("Invalid or duplicate net.yaml node");
      }
      graph.nodes.push_back({coordinate(row[3]), coordinate(row[4]), 0.});
      coordinate(row[5]);  // Existing navigation/costmap are planar.
    } else if (section == "edge") {
      if (row.size() != 6 || !edge_ids.insert(id(row[0])).second) {
        throw std::runtime_error("Invalid or duplicate net.yaml edge");
      }
      endpoints.emplace_back(id(row[3]), id(row[4]));
    } else if (section == "gps_reference") {
      if (row.size() != 4) {throw std::runtime_error("Invalid GPS reference record");}
      GpsReference ref{coordinate(row[1]), coordinate(row[2]), coordinate(row[3])};
      if (std::abs(ref.latitude)>90. || std::abs(ref.longitude)>180. ||
        !graph.gps_references.emplace(id(row[0]), ref).second)
      {throw std::runtime_error("Invalid or duplicate GPS reference");}
    } else if (section.empty()) {
      throw std::runtime_error("Missing net.yaml section");
    }
  }
  for (const auto * required : {"map", "lla_mode", "node", "edge"}) {
    if (!sections.count(required)) {throw std::runtime_error("Missing net.yaml section");}
  }
  for (const auto & ref : graph.gps_references) {
    if (!ids.count(ref.first)) {throw std::runtime_error("GPS reference node is missing");}
  }
  for (auto e : endpoints) {
    if (!ids.count(e.first) || !ids.count(e.second) || e.first == e.second) {
      throw std::runtime_error("Invalid net.yaml edge endpoints");
    }
    graph.edges.push_back({ids.at(e.first), ids.at(e.second)});
  }
  if (graph.edges.empty()) {throw std::runtime_error("net.yaml contains no roads");}
  return graph;
}

inline Graph load(const std::string & file)
{
  std::ifstream stream(file);
  if (!stream) {throw std::runtime_error("Cannot open road graph: " + file);}
  return read(stream);
}

inline double distance(Pose a, Pose b) {return std::hypot(a.x-b.x, a.y-b.y);}
inline double heading(Pose a, Pose b) {return std::atan2(b.y-a.y,b.x-a.x);}
inline Pose interpolate(Pose a, Pose b, double t)
{
  return {a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), omni::angle(a.yaw+t*omni::angle(b.yaw-a.yaw))};
}
struct Projection {std::size_t edge; double t; Pose point;};

inline Projection project(const Graph & graph, Pose p)
{
  Projection best{graph.edges.size(),0.,{}};
  double d = std::numeric_limits<double>::infinity();
  for (std::size_t i=0; i<graph.edges.size(); ++i) {
    const auto e=graph.edges[i];
    const auto a=graph.nodes[e.from], b=graph.nodes[e.to];
    const double dx=b.x-a.x, dy=b.y-a.y, length2=dx*dx+dy*dy;
    if (length2 <= 0.) {continue;}
    const double t=std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length2,0.,1.);
    const auto point=interpolate(a,b,t);
    const auto candidate=distance(p,point);
    if (candidate<d) {d=candidate;best={i,t,point};}
  }
  if (best.edge==graph.edges.size()) {throw std::runtime_error("No nonzero-length roads");}
  return best;
}

// Insert both virtual vertices together so a same-edge trip uses the actual
// subsegment, including in reverse. Crossing roads are not intersections
// unless the file explicitly shares a node.
inline std::pair<std::size_t,std::size_t> split(Graph & graph, Projection s, Projection t)
{
  const auto original=graph.edges;
  graph.edges.clear();
  std::size_t start=0, goal=0;
  for (std::size_t i=0;i<original.size();++i) {
    auto e=original[i];
    std::vector<std::pair<double,std::size_t>> cuts{{0.,e.from},{1.,e.to}};
    auto insert=[&](Projection p) {
        for (auto cut:cuts) {if (std::abs(cut.first-p.t)<1e-12) {return cut.second;}}
        auto n=graph.nodes.size();
        graph.nodes.push_back(p.point);
        cuts.emplace_back(p.t,n);
        return n;
      };
    if (s.edge==i) {start=insert(s);}
    if (t.edge==i) {goal=insert(t);}
    std::sort(cuts.begin(),cuts.end());
    for (std::size_t j=1;j<cuts.size();++j) {
      graph.edges.push_back({cuts[j-1].second,cuts[j].second});
    }
  }
  return {start,goal};
}

inline void append(std::vector<Pose> & path, Pose p)
{
  if (path.empty() || distance(path.back(),p)>1e-9 ||
    std::abs(omni::angle(path.back().yaw-p.yaw))>1e-9) {path.push_back(p);}
}
inline void append(std::vector<Pose> & path, const std::vector<Pose> & other)
{
  for (auto p:other) {append(path,p);}
}
inline void sample(std::vector<Pose> & path, Pose a, Pose b, const omni::Options & opt)
{
  const auto n=std::max(1.,std::ceil(std::max(distance(a,b)/opt.min_translation_resolution,
    std::abs(omni::angle(b.yaw-a.yaw))/opt.min_rotation_resolution)));
  append(path,a);
  for (double i=1.;i<=n;++i) {append(path,interpolate(a,b,i/n));}
}

// A* state is an oriented arc, not just a vertex: arrival heading matters
// when determining whether a turn at a junction is feasible.
inline omni::Result plan(
  Graph graph, const omni::Grid & grid, Pose start, Pose goal, double a, double b,
  const omni::Options & opt)
{
  omni::Result result;
  result.reason="road_no_path";
  if (!omni::finite(start) || !omni::finite(goal)) {return result;}
  const auto anchors=split(graph,project(graph,start),project(graph,goal));
  const auto s=anchors.first, t=anchors.second;
  auto connect=[&](Pose from, Pose to, bool heading_required, bool exact_position) {
      auto options=opt;
      options.require_goal_heading=heading_required;
      if (exact_position) {options.tolerance=0.;}
      // A coincident or short, clear connector need not build a distance field.
      if (distance(from,to)<1e-9) {
        if (!heading_required) {to.yaw=from.yaw;}
        std::vector<Pose> path;
        sample(path,from,to,options);
        if (omni::validPath(grid,path,a,b)) {return path;}
      }
      auto r=omni::plan(grid,from,to,a,b,options);
      result.expanded+=r.expanded;
      result.coarse_expanded+=r.coarse_expanded;
      result.fine_expanded+=r.fine_expanded;
      if (r.path.empty() || (exact_position && distance(r.path.back(),to)>1e-9) ||
        (heading_required && std::abs(omni::angle(r.path.back().yaw-to.yaw))>1e-9))
      {return std::vector<Pose>{};}
      return r.path;
    };
  if (s==t) {
    auto point=graph.nodes[s];point.yaw=start.yaw;
    auto entry=connect(start,point,false,true);
    if (entry.empty()) {result.reason="road_entry_failed";return result;}
    auto exit=connect(entry.back(),goal,opt.require_goal_heading,true);
    if (exit.empty()) {result.reason="road_exit_failed";return result;}
    result.path=std::move(entry);append(result.path,exit);
    result.reason="road_path";return result;
  }
  struct Arc {std::size_t from,to; Pose begin,end; double length;};
  std::vector<Arc> arcs;
  std::vector<std::vector<std::size_t>> outgoing(graph.nodes.size());
  const auto add=[&](std::size_t from,std::size_t to) {
      auto p=graph.nodes[from],q=graph.nodes[to];
      auto length=distance(p,q);
      if (length<=0.) {return;}
      p.yaw=q.yaw=heading(p,q);
      outgoing[from].push_back(arcs.size());
      arcs.push_back({from,to,p,q,length});
    };
  for (auto e:graph.edges) {add(e.from,e.to);add(e.to,e.from);}
  const auto none=arcs.size();
  std::vector<int> clear(arcs.size(),-1);
  std::vector<double> cost(arcs.size(),std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(arcs.size(),none);
  std::map<std::size_t,std::vector<Pose>> entries;
  using Item=std::pair<double,std::size_t>;
  std::priority_queue<Item,std::vector<Item>,std::greater<Item>> queue;
  const auto passable=[&](std::size_t i) {
      const auto & arc=arcs[i];
      if (clear[i]<0) {clear[i]=omni::validPath(grid,{arc.begin,arc.end},a,b);}
      return clear[i]!=0;
    };
  const auto push=[&](std::size_t i,double g,std::size_t prev) {
      if (g>=cost[i]) {return;}
      cost[i]=g;parent[i]=prev;
      queue.emplace(g+distance(arcs[i].end,graph.nodes[t]),i);
    };
  for (auto i:outgoing[s]) {
    if (!passable(i)) {continue;}
    auto entry=connect(start,arcs[i].begin,true,true);
    if (entry.empty()) {continue;}
    entries.emplace(i,std::move(entry));
    push(i,arcs[i].length,none);
  }
  if (queue.empty()) {result.reason="road_entry_failed";return result;}
  while (!queue.empty()) {
    auto item=queue.top();queue.pop();
    auto i=item.second;
    const auto & arc=arcs[i];
    if (item.first>cost[i]+distance(arc.end,graph.nodes[t])+1e-9) {continue;}
    if (arc.to==t) {
      auto exit=connect(arc.end,goal,opt.require_goal_heading,true);
      if (!exit.empty()) {
        std::vector<std::size_t> route;
        for (auto j=i;j!=none;j=parent[j]) {route.push_back(j);}
        std::reverse(route.begin(),route.end());
        result.path=entries.at(route.front());
        for (auto j:route) {
          sample(result.path,result.path.back(),arcs[j].begin,opt);
          sample(result.path,arcs[j].begin,arcs[j].end,opt);
        }
        append(result.path,exit);
        result.cost=cost[i];
        result.reason="road_path";
        return result;
      }
      result.reason="road_exit_failed";
    }
    for (auto j:outgoing[arc.to]) {
      if (!passable(j) || !omni::validPath(grid,{arc.end,arcs[j].begin},a,b)) {continue;}
      push(j,cost[i]+arcs[j].length,i);
    }
  }
  return result;
}
}  // namespace nav2_road_network_planner::road
