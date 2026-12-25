// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include "nav2_road_network_planner/road_network.hpp"
#include <iostream>

namespace road = nav2_road_network_planner::road;
namespace omni = nav2_omni_astar_planner::omni;

void check(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

int main(int argc, char ** argv)
{
  std::istringstream file("map:\n0 default\nlla_mode:\n0\nnode:\n"
    "7 0 0 2 2 0 nan nan nan\n8 0 0 8 2 0 nan nan nan\n"
    "9 0 0 8 8 0 nan nan nan\n10 0 0 2 8 0 nan nan nan\n"
    "edge:\n11 0 0 7 8 0\n12 0 0 8 9 0\n13 0 0 9 10 0\n14 0 0 10 7 0\n");
  const auto plain=file.str();
  std::istringstream with_refs(plain+"gps_reference:\n7 30.0 120.0 8.0\n8 30.0001 120.0 8.0\n9 30.0001 120.0001 8.0\n");
  auto geo=road::read(with_refs);
  check(geo.gps_references.size()==3 && geo.gps_references.at(7).latitude==30.,"GPS references parse");
  std::istringstream one_ref(plain+"gps_reference:\n7 30 120 8\n");
  check(road::read(one_ref).gps_references.size()==1,"one reference allowed for lidar");
  for (const auto * invalid : {"99 30 120 8\n", "7 91 120 8\n", "7 30 120 8\n7 30 120 8\n"}) {
    std::istringstream invalid_ref(plain+"gps_reference:\n"+invalid);
    bool rejected=false;
    try {road::read(invalid_ref);} catch (const std::exception &) {rejected=true;}
    check(rejected,"invalid GPS reference rejected");
  }
  auto graph=road::read(file);
  check(graph.nodes.size()==4 && graph.edges.size()==4,"parse graph");
  std::vector<unsigned char> cells(120*120,0);
  omni::Grid grid{cells.data(),120,120,0.,0.,.1,true};
  omni::Options opt;
  opt.min_translation_resolution=.1;
  opt.max_seconds=5.;
  opt.require_goal_heading=false;
  auto run=[&](road::Graph g, omni::Pose s, omni::Pose t) {
      auto r=road::plan(g,grid,s,t,.25,.15,opt);
      if (!r.path.empty()) {
        check(omni::validPath(grid,r.path,.25,.15),"swept validity");
        check(road::distance(r.path.front(),s)<1e-8,"start preserved");
        check(road::distance(r.path.back(),t)<1e-8,"goal preserved");
      }
      return r;
    };
  auto forward=run(graph,{3.,2.,0.},{7.,2.,0.});
  auto reverse=run(graph,{7.,2.,omni::pi},{3.,2.,omni::pi});
  check(!forward.path.empty() && !reverse.path.empty(),"same road both directions");
  check(std::abs(forward.cost-4.)<1e-8 && std::abs(reverse.cost-4.)<1e-8,"partial road cost");
  for (auto p:reverse.path) {
    check(std::abs(omni::angle(p.yaw-omni::pi))<1e-8,"reverse direction faces forward");
  }
  auto turn=run(graph,{3.,2.,0.},{8.,7.,omni::pi/2});
  check(!turn.path.empty(),"turn route");
  bool rotation=false;
  for (std::size_t i=1;i<turn.path.size();++i) {
    auto p=turn.path[i-1],q=turn.path[i];
    if (road::distance(p,q)<1e-8 && std::abs(omni::angle(q.yaw-p.yaw))>1e-5) {
      rotation=true;
      check(std::abs(omni::angle(q.yaw-p.yaw))<=opt.min_rotation_resolution+1e-8,
        "rotation resolution");
    }
  }
  check(rotation,"explicit same XY rotation");
  auto off=run(graph,{3.,1.,0.},{7.,1.,0.});
  check(!off.path.empty(),"Omni connectors");
  auto same=run(graph,{3.,1.,0.},{3.,.8,0.});
  check(!same.path.empty(),"coincident projections");
  cells[20*120+50]=254;
  auto detour=run(graph,{3.,2.,omni::pi},{7.,2.,omni::pi});
  check(!detour.path.empty() && detour.cost>15.,"alternate road around obstacle");
  graph.edges={{0,1},{2,3}};
  check(run(graph,{3.,2.,0.},{3.,8.,0.}).path.empty(),"disconnected graph cannot jump");
  std::istringstream bad("map:\n0 default\nlla_mode:\n0\nnode:\n0 0 0 1 2 0 nan nan nan\nedge:\n0 0 0 0 8 0\n");
  bool threw=false;
  try {road::read(bad);} catch (const std::exception &) {threw=true;}
  check(threw,"invalid endpoint rejected");
  if (argc>1) {
    auto reference=road::load(argv[1]);
    check(reference.nodes.size()==47 && reference.edges.size()==55,"reference graph");
    std::cout << "Reference graph: " << reference.nodes.size() << " nodes, " <<
      reference.edges.size() << " edges\n";
  }
  std::cout << "Road network tests passed\n";
}
