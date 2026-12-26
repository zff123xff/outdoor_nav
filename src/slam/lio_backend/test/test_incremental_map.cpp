#include "incremental_mapper.hpp"
#include <cassert>
#include <iostream>
#include <unistd.h>

using namespace incremental_map;
int main(){
  Lattice lattice(.1,10.);
  Key k{};
  assert(lattice.key({-.01,-10.01,0.},k));
  assert((lattice.block(k)==Key{-1,-2,0}));
  auto root=fs::temp_directory_path()/("incremental_map_test_"+std::to_string(getpid()));
  fs::remove_all(root);fs::create_directory(root);
  try {
    const auto input=root/"old.pcd";
    {
      std::ofstream f(input,std::ios::binary);
      // Points far apart force many blocks; central obstacle and static anchors.
      pcd_header(f,2002);
      for(int i=0;i<2000;++i){Point p{float(i*10+20.05),.05f,.05f,1};f.write(reinterpret_cast<const char*>(&p),sizeof(p));}
      for(Point p: {Point{1.05f,.05f,.05f,1},Point{3.05f,.05f,.05f,1}})f.write(reinterpret_cast<const char*>(&p),sizeof(p));
    }
    MapConfig cfg;cfg.cache_bytes=1024*1024;cfg.high=.8;cfg.low=.5;
    WorkingMap map(input,root/"map",cfg);
    assert(map.stats().points==2002);
    Key old{},added{};
    const Point fresh{-10.05f,.05f,.05f,4};
    assert(lattice.key({1.05,.05,.05},old));assert(lattice.key(fresh.xyz(),added));
    map.erase(old);map.set(added,fresh);
    assert(!map.contains(old)&&map.contains(added));
    // Force swaps; confirm the overlay tombstone survives and original stays immutable.
    for(int i=0;i<2000;++i){
      Point p{float(i*10+20.05),.05f,.05f,2};
      Key cell{};assert(lattice.key(p.xyz(),cell));map.set(cell,p);
    }
    assert(!map.contains(old));
    assert(map.stats().resident_blocks < map.stats().blocks);
    assert(map.crop({1.,0.,0.},{1.1,.1,.1},true).size()==1);
    assert(map.crop({1.,0.,0.},{1.1,.1,.1},false).empty());
    assert(map.preview(23).size()<=23);
    auto n=map.export_pcd(root/"saved.pcd");assert(n==2002);
    size_t old_hits=0,new_hits=0,total=0;
    import_pcd(root/"saved.pcd",[&](Point p){Key cell{};assert(lattice.key(p.xyz(),cell));old_hits+=cell==old;new_hits+=cell==added;++total;});
    assert(total==2002&&old_hits==0&&new_hits==1);
    // Explicit empty-block case: eviction and reloading must never resurrect base.
    Key isolated{};assert(lattice.key({20.05,.05,.05},isolated));
    map.erase(isolated);assert(!map.contains(isolated));
    assert(map.export_pcd(root/"second.pcd")==2001);
    assert(!map.contains(isolated));
    // Evidence: five free acquisitions remove old obstacle; duplicate stamp
    // and same-frame hit veto do not count toward clearing.
    EvidenceConfig ec;ec.rate_hz=10;ec.min_free=5;ec.min_hit=3;
    IncrementalMapper mapper(input,root/"mapping",cfg,ec);
    const Vec3 origin{.05,.05,.05};
    const Point end{3.05f,.05f,.05f,1}, hit{1.05f,.05f,.05f,1}, candidate{4.05f,.05f,.05f,1};
    int64_t stamp=1000000000;
    for(int i=0;i<5;++i){mapper.update(origin,{end,hit},stamp,true);stamp+=200000000;}
    for(int i=0;i<4;++i){
      auto r=mapper.update(origin,{end,candidate},stamp,true);assert(r.removed==0);
      assert(!mapper.update(origin,{end},stamp,true).applied);
      stamp+=200000000;
    }
    assert(mapper.update(origin,{end,candidate},stamp,true).removed==1);
    n=mapper.export_pcd(root/"evidence.pcd");assert(n==2002);
    old_hits=0;import_pcd(root/"evidence.pcd",[&](Point p){Key cell{};assert(lattice.key(p.xyz(),cell));old_hits+=cell==old;});
    assert(!old_hits);
    // Simulate an asynchronously failed atomic rename: never mark dirty data
    // as persisted and never silently reload the stale file.
    {
      BlockCache cache(root/"fault",lattice,1024*1024,.9,.7);
      const Key block=lattice.block(added);
      cache.set(block,lattice.slot(added),fresh);
      fs::create_directory(root/"fault"/lattice.name(block));
      bool failed=false;
      try {cache.flush();}catch(const std::exception&){failed=true;}
      assert(failed);
      failed=false;
      try {cache.contains(block,lattice.slot(added));}catch(const std::exception&){failed=true;}
      assert(failed);
    }
    fs::remove_all(root);
    std::cout<<"incremental map tests passed\n";
  } catch(...){fs::remove_all(root);throw;}
}
