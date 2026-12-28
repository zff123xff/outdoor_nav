#include "incremental_mapper.hpp"
#include "tentative_uncertainty.hpp"
#include <cassert>
#include <iostream>
#include <unistd.h>
#include <thread>
#include <atomic>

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
    // Live geometry grows without any NDT call. Only independently validated
    // historical edits are visible in the reference crop.
    IncrementalMapper growth(input,root/"growth",cfg,ec);
    const Vec3 lo{-40.,-1.,-1.}, hi{5.,1.,1.};
    const Point extension{-4.05f,.05f,.05f,7}, future{-5.05f,.05f,.05f,8};
    const Point replacement{1.05f,.05f,.05f,99};
    auto identity=[](Point p)->std::optional<Point>{return p;};
    auto has_point=[](const IncrementalMapper::TargetSnapshot &snap,Point p){
      return std::any_of(snap.points.begin(),snap.points.end(),[&](const Point &q){
        return p.x==q.x&&p.y==q.y&&p.z==q.z&&p.intensity==q.intensity;
      });
    };
    assert(target_source(false,true,true)==TargetSource::Prior);
    assert(target_source(false,false,false)==TargetSource::Prior);
    assert(target_source(true,false,false)==TargetSource::Working);
    assert(target_source(true,true,false)==TargetSource::Prior);
    assert(target_source(true,false,true)==TargetSource::Prior);
    auto initial=growth.crop(lo,hi,TargetSource::Working);
    stamp=1000000000LL;
    for(int i=0;i<3;++i){
      auto result=growth.update(origin,{extension,extension,replacement},stamp,true, {1.,0.,0.},true);
      assert(result.applied&&result.added==size_t(i==2));
      assert(!growth.update(origin,{extension},stamp,true).applied);
      stamp+=200000000;
    }
    assert(has_point(growth.crop(lo,hi,TargetSource::Live),extension));
    assert(has_point(growth.crop(lo,hi,TargetSource::Live),replacement));
    assert(!has_point(growth.crop(lo,hi,TargetSource::Working),extension));
    assert(has_point(growth.crop(lo,hi,TargetSource::Working),hit));
    assert(growth.revision()>0&&growth.reference_revision()==0);
    assert(growth.export_pcd(root/"lio_saved.pcd")==2003);
    assert(growth.export_pcd(root/"ndt_reference.pcd",true)==2002);
    const auto live_revision=growth.revision();
    assert(growth.validate_reference(stamp-200000000,identity)==0); // current frame excluded
    // Later acquisition must never enter an older NDT result.
    for(int i=0;i<3;++i){
      assert(growth.update(origin,{future},stamp,true, {1.,0.,0.},true).applied);
      stamp+=200000000;
    }
    assert(growth.validate_reference(1600000000LL,identity)==2);
    assert(growth.reference_revision()==1&&growth.revision()>live_revision);
    const auto reference=growth.crop(lo,hi,TargetSource::Working);
    assert(has_point(reference,extension)&&has_point(reference,replacement));
    assert(!has_point(reference,future)&&!has_point(initial,extension));
    assert(!has_point(growth.crop(lo,hi,TargetSource::Prior),extension));
    growth.discard_tentative();

    // A degraded alignment budget may allow new geometry but not destructive
    // old edits. Disabling old edits also discards accumulated free votes.
    const Point unknown{-6.05f,.05f,.05f,6};
    for(int i=0;i<5;++i){
      assert(growth.update(origin,{end,unknown},stamp,true,{1.,0.,0.},false).applied);
      stamp+=200000000;
    }
    assert(has_point(growth.crop(lo,hi,TargetSource::Live),unknown));
    assert(has_point(growth.crop(lo,hi,TargetSource::Live),replacement));
    for(int i=0;i<4;++i){
      auto result=growth.update(origin,{end},stamp,true,{1.,0.,0.},true);
      assert(result.applied&&result.removed==0);stamp+=200000000;
    }
    assert(growth.update(origin,{end},stamp,true,{1.,0.,0.},true).removed==1);
    stamp+=200000000;
    assert(!has_point(growth.crop(lo,hi,TargetSource::Live),replacement));
    assert(has_point(growth.crop(lo,hi,TargetSource::Working),replacement));
    assert(has_point(growth.crop(lo,hi,TargetSource::Prior),hit));
    const auto after_clear=growth.revision();
    assert(growth.validate_reference(stamp,identity)>0);
    assert(!has_point(growth.crop(lo,hi,TargetSource::Working),replacement));
    assert(growth.revision()==after_clear);
    growth.discard_tentative();

    // A real return in the foreground vetoes clearing behind it; a too
    // uncertain endpoint distance cannot replace or clear the old voxel.
    IncrementalMapper visibility(input,root/"visibility",cfg,ec);
    for(int i=1;i<=5;++i){
      const auto result=visibility.update(origin,{hit,candidate},i*200000000LL,true);
      assert(result.applied&&result.removed==0);
    }
    assert(has_point(visibility.crop(lo,hi,TargetSource::Live),end));
    for(int i=6;i<=10;++i){
      const auto result=visibility.update(origin,{replacement,candidate},i*200000000LL,true,{1.,0.,0.},true,.5);
      assert(result.applied&&result.removed==0);
    }
    assert(has_point(visibility.crop(lo,hi,TargetSource::Live),hit));
    assert(has_point(visibility.crop(lo,hi,TargetSource::Live),end));

    // A failed correction consistency check can never roll back live edits
    // or move unvalidated geometry into the NDT view.
    IncrementalMapper pending(input,root/"pending",cfg,ec);
    for(int i=1;i<=3;++i)assert(pending.update(origin,{extension},i*200000000LL,true).applied);
    assert(pending.validate_reference(800000000LL,[](Point)->std::optional<Point>{return std::nullopt;})==0);
    assert(pending.reference_revision()==0);
    assert(pending.export_pcd(root/"pending_only.pcd")==2003);
    assert(pending.export_pcd(root/"pending_reference.pcd",true)==2002);
    pending.freeze_tentative();
    assert(pending.tentative_preview(100).frozen);
    assert(pending.validate_reference(900000000LL,identity)==0);
    pending.discard_tentative();
    assert(!pending.tentative_preview(100).frozen);
    assert(has_point(pending.crop(lo,hi,TargetSource::Live),extension));

    // High-quality continuous LIO can continue well beyond the former 5 s/3 m
    // limit. The budget is a monotone path/time/quality drift proxy, not a sum
    // of correlated absolute posterior covariances.
    DriftConfig drift_cfg;
    assert(drift_cfg.valid());
    DriftBudget drift;
    const LioUncertainty good{.02,.01}, degraded{.20,.10};
    drift.reset(1000000000LL,good);
    for(int i=1;i<=20;++i)
      assert(drift.advance(1000000000LL+i*500000000LL,.25,0.,good,drift_cfg)==DriftResult::Accepted);
    assert(drift.elapsed_s==10.&&drift.path_m==5.&&drift.can_promote(drift_cfg));
    const auto initial_risk=drift.position();
    const auto watermark=drift.stamp;
    assert(drift.advance(watermark,10.,0.,good,drift_cfg)==DriftResult::NonMonotonic);
    assert(drift.position()==initial_risk&&drift.stamp==watermark);
    assert(drift.advance(watermark+500000000LL,0.,0.,degraded,drift_cfg)==DriftResult::Accepted);
    const auto elevated=drift.position();
    assert(elevated>initial_risk);
    assert(drift.advance(watermark+1000000000LL,0.,0.,good,drift_cfg)==DriftResult::Accepted);
    assert(drift.position()>=elevated); // covariance reduction cannot refund drift
    assert(drift.advance(watermark+4000000000LL,0.,0.,good,drift_cfg)==DriftResult::InputGap);
    assert(!drift.can_promote(drift_cfg));
    drift.reset(1000000000LL,good);
    // Turning in place still consumes drift; good geometry doesn't imply zero risk.
    for(int i=1;i<1000&&drift.usable;++i)
      drift.advance(1000000000LL+i*500000000LL,0.,.5,good,drift_cfg);
    assert(!drift.within(drift_cfg)&&!drift.can_promote(drift_cfg));
    drift.reset(1000000000LL,good);
    assert(drift.advance(1500000000LL,0.,0.,{1.,.1},drift_cfg)==DriftResult::Invalid);
    assert(!drift.can_promote(drift_cfg));
    drift.reset(1000000000LL,good);
    assert(drift.advance(1500000000LL,0.,0.,good,drift_cfg)==DriftResult::Accepted);

    // An expired *unconfirmed* vote must not create a new voxel. Confirmed
    // LIO geometry stays in the real map, independently of NDT and vote expiry.
    IncrementalMapper retained(input,root/"retained",cfg,ec);
    for(int i=1;i<=3;++i)
      assert(retained.update(origin,{extension},1000000000LL+i*200000000LL,true).applied);
    assert(retained.update(origin,{future},2000000000LL,true).applied);
    assert(retained.update(origin,{future},8000000000LL,true).applied);
    assert(retained.update(origin,{future},8200000000LL,true).applied);
    assert(has_point(retained.crop(lo,hi,TargetSource::Live),extension));
    assert(!has_point(retained.crop(lo,hi,TargetSource::Live),future));
    assert(retained.update(origin,{future},8400000000LL,true).added==1);
    assert(retained.validate_reference(8400000000LL,identity)==1);
    assert(!has_point(retained.crop(lo,hi,TargetSource::Working),future));

    // Journal cap limits NDT eligibility, not live map writes. No untracked
    // edit can leak into the reference, even once the pending journal is full.
    EvidenceConfig tiny=ec;tiny.max_tentative_voxels=1;
    IncrementalMapper bounded(input,root/"bounded",cfg,tiny);
    for(int i=1;i<=3;++i)assert(bounded.update(origin,{extension,future},i*200000000LL,true).applied);
    auto bounded_preview=bounded.tentative_preview(100);
    assert(bounded_preview.cells==1&&bounded_preview.capacity_limited&&bounded_preview.untracked>0);
    assert(has_point(bounded.crop(lo,hi,TargetSource::Live),extension));
    assert(has_point(bounded.crop(lo,hi,TargetSource::Live),future));
    assert(bounded.export_pcd(root/"bounded.pcd")==2004);
    assert(bounded.validate_reference(800000000LL,identity)==1);
    assert(bounded.export_pcd(root/"bounded_ref.pcd",true)==2003);

    // Concurrent LIO updates/export and NDT crop are serialized by the map
    // owner. NDT cannot see live writes until independent validation.
    IncrementalMapper concurrent(input,root/"concurrent",cfg,ec);
    std::atomic<bool> start{false};
    std::thread acquisition([&]{
      while(!start.load())std::this_thread::yield();
      for(int i=1;i<=30;++i)assert(concurrent.update(origin,{extension},i*200000000LL,true).applied);
    });
    start.store(true);
    for(int i=0;i<3;++i){
      assert(!has_point(concurrent.crop(lo,hi,TargetSource::Working),extension));
      assert(concurrent.export_pcd(root/("concurrent_"+std::to_string(i)+".pcd"),true)==2002);
      auto n_live=concurrent.export_pcd(root/("concurrent_live_"+std::to_string(i)+".pcd"));
      assert(n_live==2002||n_live==2003);
    }
    acquisition.join();
    assert(concurrent.validate_reference(6200000000LL,identity)==1);
    assert(concurrent.export_pcd(root/"concurrent_validated.pcd",true)==2003);

    // Revision-only refresh is rate limited; movement and a new relocation
    // generation or target source switch force immediate invalidation.
    TargetSnapshotState cache;
    constexpr int64_t period=1000000000, t=10000000000;
    assert(cache.needs_refresh(TargetSource::Prior,0,1,false,t,period));
    cache={TargetSource::Prior,0,1,t,true};
    assert(!cache.needs_refresh(TargetSource::Prior,4,1,false,t+period,period));
    assert(cache.needs_refresh(TargetSource::Working,4,1,false,t+1,period));
    cache={TargetSource::Working,4,1,t,true};
    assert(!cache.needs_refresh(TargetSource::Working,4,1,false,t+period,period));
    assert(!cache.needs_refresh(TargetSource::Working,5,1,false,t+period-1,period));
    assert(cache.needs_refresh(TargetSource::Working,5,1,false,t+period,period));
    assert(cache.needs_refresh(TargetSource::Working,4,1,true,t+1,period));
    assert(cache.needs_refresh(TargetSource::Prior,4,2,false,t+1,period));
    assert(cache.needs_refresh(TargetSource::Working,4,2,false,t+1,period));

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
