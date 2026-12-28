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
    // Simulate accepted poses extending into a completely new block.
    // Immutable snapshots must not acquire the current scan's new points.
    IncrementalMapper growth(input,root/"growth",cfg,ec);
    const Vec3 lo{-40.,-1.,-1.}, hi{5.,1.,1.};
    const Point fresh_region{-10.05f,.05f,.05f,4};
    const Point next_region{-20.05f,.05f,.05f,5};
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
    auto prior=growth.crop(lo,hi,TargetSource::Prior);
    auto frozen=growth.crop(lo,hi,TargetSource::Working);
    assert(prior.revision==0&&frozen.revision==0);
    assert(!has_point(frozen,fresh_region)&&has_point(prior,hit));
    // Two observations are not sufficient; a failed match clears temporary
    // evidence without touching committed geometry or advancing the revision.
    stamp=1000000000;
    for(int i=0;i<2;++i){
      auto r=growth.update(origin,{fresh_region},stamp,true);
      assert(r.applied&&r.added==0&&growth.revision()==0);
      stamp+=200000000;
    }
    growth.reset_evidence();
    assert(growth.revision()==0);
    for(int i=0;i<3;++i){
      auto r=growth.update(origin,{fresh_region},stamp,i==2);
      assert(r.applied&&r.added==size_t(i==2));
      stamp+=200000000;
    }
    assert(growth.revision()==1);
    auto expanded=growth.crop(lo,hi,TargetSource::Working);
    assert(expanded.revision==1&&has_point(expanded,fresh_region));
    assert(!has_point(frozen,fresh_region)); // no self-matching via a mutable target
    assert(!has_point(growth.crop(lo,hi,TargetSource::Prior),fresh_region));
    // A further extension can use already-committed new geometry as an anchor.
    // The real NDT solver is not exercised by this dependency-free test.
    for(int i=0;i<3;++i){
      auto r=growth.update(origin,{next_region},stamp,i==2);
      assert(r.applied&&r.added==size_t(i==2));
      stamp+=200000000;
    }
    assert(growth.revision()==2);
    assert(has_point(growth.crop(lo,hi,TargetSource::Working),next_region));
    assert(!has_point(expanded,next_region));
    assert(!has_point(growth.crop(lo,hi,TargetSource::Prior),next_region));
    // Overwrite an existing voxel and clear a prior obstacle using real free
    // observations. Normal tracking sees the merged geometry, relocation the prior.
    Point replacement=fresh_region;replacement.intensity=9;
    auto changed=growth.update(origin,{replacement},stamp,true);stamp+=200000000;
    assert(changed.replaced==1&&growth.revision()==3);
    auto before_clear=growth.crop(lo,hi,TargetSource::Working);
    for(int i=0;i<5;++i){
      auto r=growth.update(origin,{end},stamp,false);
      assert(r.applied&&r.removed==size_t(i==4));stamp+=200000000;
    }
    auto merged=growth.crop(lo,hi,TargetSource::Working);
    assert(merged.revision==4&&has_point(merged,replacement)&&!has_point(merged,hit));
    assert(has_point(before_clear,hit));
    assert(has_point(growth.crop(lo,hi,TargetSource::Prior),hit));
    assert(!growth.update(origin,{end},stamp-200000000,true).applied);
    assert(growth.revision()==4);
    const auto preview=growth.try_preview(23);
    assert(preview&&preview->revision==4&&preview->added==2&&preview->removed==1);
    assert(growth.export_pcd(root/"growth.pcd")==2003);
    size_t extensions=0;
    import_pcd(root/"growth.pcd",[&](Point p){
      extensions+=p.x==replacement.x||p.x==next_region.x;
    });
    assert(extensions==2);

    // Independent LIO acquisition layer: duplicate stamps/rays cannot vote twice,
    // no self-match, no free-space/old overwrite, and export is committed only.
    IncrementalMapper pending(input,root/"pending",cfg,ec);
    const Point extension{-4.05f,.05f,.05f,7}, future{-5.05f,.05f,.05f,8};
    const Point overwrite{1.05f,.05f,.05f,99};
    auto identity=[](Point p)->std::optional<Point>{return p;};
    stamp=1000000000;
    for(int i=0;i<2;++i){
      assert(pending.stage(origin,{extension,extension,overwrite},stamp));
      assert(!pending.stage(origin,{extension},stamp));
      stamp+=100000000;
    }
    assert(pending.tentative_preview(100).points.empty());
    assert(pending.stage(origin,{extension,overwrite},stamp));
    assert(pending.tentative_preview(100).points.size()==2);
    auto independent=pending.crop(lo,hi,TargetSource::Working);
    assert(!has_point(independent,extension)&&has_point(independent,hit));
    assert(pending.revision()==0&&pending.export_pcd(root/"pending_only.pcd")==2002);
    assert(pending.promote(stamp,identity)==0); // current frame cannot qualify
    for(int i=0;i<3;++i){
      stamp+=100000000;
      assert(pending.stage(origin,{extension,overwrite},stamp));
    }
    const auto matched_stamp=stamp+100000000;
    for(int i=0;i<3;++i){
      stamp+=100000000;
      assert(pending.stage(origin,{extension,future},stamp));
    }
    assert(pending.promote(matched_stamp,identity)==1);
    assert(pending.revision()==1);
    auto recovered=pending.crop(lo,hi,TargetSource::Working);
    assert(has_point(recovered,extension)&&has_point(recovered,hit));
    assert(!has_point(recovered,future)&&!has_point(recovered,overwrite));
    assert(!has_point(independent,extension));
    for(int i=0;i<3;++i){
      stamp+=100000000;assert(pending.stage(origin,{future},stamp));
    }
    assert(pending.promote(stamp+1,[](Point)->std::optional<Point>{return std::nullopt;})==0);
    assert(pending.tentative_preview(100).cells==0);
    for(int i=0;i<3;++i){
      stamp+=100000000;assert(pending.stage(origin,{future},stamp));
    }
    pending.discard_tentative();
    assert(pending.promote(stamp+1,identity)==0);
    assert(pending.export_pcd(root/"promoted.pcd")==2003);
    for(int i=0;i<3;++i){
      stamp+=100000000;assert(pending.stage(origin,{future},stamp));
    }
    assert(pending.promote(stamp+6000000000LL,identity)==0); // expired evidence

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

    // Retain three-hit geometry across the vote window, but never let one/two
    // old votes complete a confirmation after a long absence. A validated
    // session can promote older confirmed cells without using future hits.
    IncrementalMapper retained(input,root/"retained",cfg,ec);
    for(int i=1;i<=3;++i)
      assert(retained.stage(origin,{extension},1000000000LL+i*100000000LL));
    assert(retained.stage(origin,{future},2000000000LL));
    assert(retained.stage(origin,{future},8000000000LL));
    assert(retained.stage(origin,{future},8100000000LL));
    auto retained_preview=retained.tentative_preview(100);
    assert(retained_preview.confirmed==1&&retained_preview.cells==2);
    assert(!has_point(retained.crop(lo,hi,TargetSource::Working),extension));
    assert(retained.export_pcd(root/"retained.pcd")==2002);
    assert(retained.stage(origin,{future},8200000000LL));
    assert(retained.promote(8200000000LL,identity,true)==1);
    const auto retained_result=retained.crop(lo,hi,TargetSource::Working);
    assert(has_point(retained_result,extension)&&!has_point(retained_result,future));

    // Distance/time bound preserves a read-only preview instead of erasing it.
    IncrementalMapper frozen_layer(input,root/"frozen_layer",cfg,ec);
    for(int i=1;i<=3;++i)assert(frozen_layer.stage(origin,{extension},i*100000000LL));
    frozen_layer.freeze_tentative();
    const auto frozen_preview=frozen_layer.tentative_preview(100);
    assert(frozen_preview.frozen&&frozen_preview.cells==1&&frozen_preview.confirmed==1);
    assert(frozen_layer.tentative_preview(0).confirmed==1);
    assert(!frozen_layer.stage(origin,{future},400000000LL));
    assert(frozen_layer.promote(500000000LL,identity)==0);
    assert(frozen_layer.tentative_preview(100).points.size()==1);
    assert(frozen_layer.revision()==0);
    assert(!has_point(frozen_layer.crop(lo,hi,TargetSource::Working),extension));
    assert(frozen_layer.export_pcd(root/"frozen.pcd")==2002);
    frozen_layer.discard_tentative();
    assert(!frozen_layer.tentative_preview(100).frozen);
    assert(frozen_layer.stage(origin,{future},600000000LL));

    // A bounded layer does not evict committed blocks or exceed its own cap.
    EvidenceConfig tiny=ec;tiny.max_frame_voxels=3;tiny.max_evidence=4;tiny.max_tentative_voxels=4;
    IncrementalMapper bounded(input,root/"bounded",cfg,tiny);
    const Point a{-2.05f,.05f,.05f,1}, b{-3.05f,.05f,.05f,1};
    const Point c{-4.05f,.05f,.05f,1}, d{-5.05f,.05f,.05f,1}, e{-6.05f,.05f,.05f,1};
    assert(bounded.stage(origin,{a,b,c},1000000000));
    assert(bounded.stage(origin,{d,e},1100000000));
    assert(bounded.tentative_preview(100).cells==4);
    assert(bounded.tentative_preview(100).capacity_limited);
    assert(bounded.revision()==0);
    // Concurrent staging/cropping/export must always see only committed geometry.
    IncrementalMapper concurrent(input,root/"concurrent",cfg,ec);
    std::atomic<bool> start{false};
    std::thread acquisition([&]{
      while(!start.load())std::this_thread::yield();
      for(int i=1;i<=30;++i)assert(concurrent.stage(origin,{extension},i*100000000LL));
    });
    start.store(true);
    for(int i=0;i<3;++i){
      assert(!has_point(concurrent.crop(lo,hi,TargetSource::Working),extension));
      assert(concurrent.export_pcd(root/("concurrent_"+std::to_string(i)+".pcd"))==2002);
    }
    acquisition.join();
    assert(concurrent.promote(3100000000LL,identity)==1);
    assert(concurrent.export_pcd(root/"concurrent_validated.pcd")==2003);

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
