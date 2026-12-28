#pragma once
#include "block_cache.hpp"
#include "block_map_io.hpp"
#include <set>

namespace incremental_map {
struct MapConfig {
  double leaf=.1,block_m=10.,high=.9,low=.7;
  size_t cache_bytes=512*1024*1024, max_crop_points=1500000;
};
struct MapStats {size_t blocks=0,points=0,resident_blocks=0,resident_bytes=0;};
// Original map is immutable and stored as partitioned reference blocks. The
// logical working map uses COW overlays; no duplicate full cloud in RAM.
// Caller serializes all operations. Cache is session-private, not a crash journal.
class WorkingMap {
  Lattice lattice_;
  MapConfig cfg_;
  fs::path root_;
  BlockCache base_,overlay_,reference_;
  std::string fault_;
  static fs::path create_root(fs::path root){
    if(!fs::create_directories(root))throw std::runtime_error("working cache path already exists");
    return root;
  }
  void check()const{if(!fault_.empty())throw std::runtime_error(fault_);}
  BlockCache &owner(Key k){return overlay_.has(k)?overlay_:base_;}
  BlockCache &reference_owner(Key k){return reference_.has(k)?reference_:base_;}
  template<class Visitor> void blocks(Visitor visit,bool reference=false){
    auto &layer=reference?reference_:overlay_;
    for(const auto &entry:base_.index())if(!layer.has(entry.first)&&entry.second.count)visit(base_,entry.first,entry.second.count);
    for(const auto &entry:layer.index())if(entry.second.count)visit(layer,entry.first,entry.second.count);
  }
  template<class Action> void mutate(Action action){
    check();
    try{action();}
    catch(const std::exception &e){fault_=std::string("working map write fault; export blocked: ")+e.what();throw;}
  }
 public:
  WorkingMap(const fs::path &prior,const fs::path &root,MapConfig cfg):
    lattice_(cfg.leaf,cfg.block_m),cfg_(cfg),root_(create_root(root)),
    base_(root_/"prior",lattice_,cfg.cache_bytes/3,cfg.high,cfg.low),
    overlay_(root_/"overlay",lattice_,cfg.cache_bytes/3,cfg.high,cfg.low),
    reference_(root_/"ndt_reference",lattice_,cfg.cache_bytes-2*(cfg.cache_bytes/3),cfg.high,cfg.low){
    if(cfg.cache_bytes<1024*1024||cfg.max_crop_points<100)throw std::invalid_argument("invalid map limits");
    import_pcd(prior,[&](Point p){
      Key k{};if(!lattice_.key(p.xyz(),k))throw std::runtime_error("prior PCD point outside lattice");
      base_.set(lattice_.block(k),lattice_.slot(k),p);
    });
    base_.flush();
    if(stats().points<100)throw std::runtime_error("prior has fewer than 100 occupied voxels");
  }
  const Lattice &lattice()const{return lattice_;}
  bool contains(Key k){check();return owner(lattice_.block(k)).contains(lattice_.block(k),lattice_.slot(k));}
  void set(Key k,Point p){
    mutate([&]{auto b=lattice_.block(k);overlay_.clone_from(base_,b);overlay_.set(b,lattice_.slot(k),p);});
  }
  void erase(Key k){
    if(!contains(k))return;
    mutate([&]{auto b=lattice_.block(k);overlay_.clone_from(base_,b);overlay_.erase(b,lattice_.slot(k));});
  }
  // Separate COW view for NDT. Live writes never modify this view.
  void reference_set(Key k,Point p){
    mutate([&]{auto b=lattice_.block(k);reference_.clone_from(base_,b);reference_.set(b,lattice_.slot(k),p);});
  }
  void reference_erase(Key k){
    check();auto b=lattice_.block(k);
    if(!reference_owner(b).contains(b,lattice_.slot(k)))return;
    mutate([&]{reference_.clone_from(base_,b);reference_.erase(b,lattice_.slot(k));});
  }
  // Relocalization uses immutable prior geometry. Tracking can crop the merged
  // working map (including overlay tombstones and new blocks). The returned
  // value is an independent snapshot, never mutable geometry shared with NDT.
  std::vector<Point> crop(const Vec3 &lo,const Vec3 &hi,bool prior_only,bool reference=false){
    check();
    Key a{},b{};
    if(!lattice_.in(lo,lo,hi)||!lattice_.key(lo,a)||!lattice_.key(hi,b))throw std::invalid_argument("invalid crop bounds");
    a=lattice_.block(a);b=lattice_.block(b);
    const int64_t nx=int64_t(b.x)-a.x+1,ny=int64_t(b.y)-a.y+1,nz=int64_t(b.z)-a.z+1;
    if(nx<1||ny<1||nz<1||nx>100||ny>100||nz>100||nx*ny*nz>100000)throw std::runtime_error("crop block range too large");
    std::vector<Point> out;
    for(int64_t x=a.x;x<=b.x;++x)for(int64_t y=a.y;y<=b.y;++y)for(int64_t z=a.z;z<=b.z;++z){
      Key k{int32_t(x),int32_t(y),int32_t(z)};
      auto &cache=prior_only?base_:(reference?reference_owner(k):owner(k));
      cache.visit_cached(k,[&](const Block &block){
        for(const auto &v:block)if(lattice_.in(v.second.xyz(),lo,hi)){
          if(out.size()>=cfg_.max_crop_points)throw std::runtime_error("NDT crop point limit exceeded");
          out.push_back(v.second);
        }
      });
    }
    return out;
  }
  MapStats stats(){
    check();MapStats s;
    blocks([&](BlockCache&,Key,size_t n){++s.blocks;s.points+=n;});
    s.resident_blocks=base_.resident_blocks()+overlay_.resident_blocks()+reference_.resident_blocks();
    s.resident_bytes=base_.bytes_resident()+overlay_.bytes_resident()+reference_.bytes_resident();
    return s;
  }
  std::vector<Point> preview(size_t limit){
    check();std::vector<Point> out;if(!limit)return out;
    // Preview never loads cold blocks or changes LRU. Reserve a bounded
    // coarse global sample from the block index, then draw resident geometry.
    // It is a display only; export always visits every occupied voxel.
    const auto global=stats();
    const size_t block_limit=std::max<size_t>(1,limit/4);
    const size_t block_step=std::max<size_t>(1,(global.blocks+block_limit-1)/block_limit);
    size_t block_i=0;
    blocks([&](BlockCache &c,Key k,size_t){
      if(block_i++%block_step==0 && out.size()<block_limit){
        if(auto p=c.sample(k))out.push_back(*p);
      }
    });
    size_t resident_points=0;
    blocks([&](BlockCache &c,Key k,size_t n){if(c.resident(k))resident_points+=n;});
    if(resident_points && out.size()<limit){
      const size_t remaining=limit-out.size();
      const size_t step=(resident_points-1)/remaining+1;
      size_t offset=0;
      blocks([&](BlockCache &c,Key k,size_t){
        if(!c.resident(k))return;
        c.visit(k,[&](const Block &b){
          for(const auto &v:b)if(offset++%step==0 && out.size()<limit)out.push_back(v.second);
        });
      });
    }
    return out;
  }
  size_t export_pcd(const fs::path &path,bool reference=false){
    check();base_.flush();overlay_.flush();reference_.flush();
    size_t n=0;blocks([&](BlockCache&,Key,size_t count){n+=count;},reference);if(!n&&!reference)throw std::runtime_error("empty working map");
    std::ofstream out(path,std::ios::binary|std::ios::trunc);
    pcd_header(out,n);size_t written=0;
    blocks([&](BlockCache &c,Key k,size_t){
      c.visit(k,[&](const Block &b){for(const auto &v:b){out.write(reinterpret_cast<const char*>(&v.second),sizeof(Point));++written;}});
      if(!out)throw std::runtime_error("PCD export write failed");
    },reference);
    out.close();if(!out||written!=n)throw std::runtime_error("incomplete PCD export");
    return n;
  }
};
}
