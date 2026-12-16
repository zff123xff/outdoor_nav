#include "scheduler_mailbox.hpp"
#include <atomic>
#include <cassert>
#include <memory>
#include <thread>
#include <vector>
using fast_lio_scheduler::SensorInbox;
using fast_lio_scheduler::SensorKind;
using fast_lio_scheduler::LatestPreview;
int main() {
  {
    SensorInbox<std::unique_ptr<int>> box(2, 3);
    assert(box.push(SensorKind::imu, std::make_unique<int>(1)));
    assert(box.push(SensorKind::lidar, std::make_unique<int>(2)));
    assert(box.push(SensorKind::imu, std::make_unique<int>(3)));
    auto batch = box.take();
    assert(!batch.fault && batch.lidar == 1 && batch.imu == 2);
    for (int i=1; i<=3; ++i) { assert(*batch.events.front().payload == i); batch.events.pop_front(); }
    assert(box.take().events.empty());
    assert(box.push(SensorKind::lidar, std::make_unique<int>(4)));
    assert(box.push(SensorKind::lidar, std::make_unique<int>(5)));
    assert(!box.push(SensorKind::lidar, std::make_unique<int>(6)));
    assert(box.faulted() && box.take().fault);
    assert(!box.push(SensorKind::imu, std::make_unique<int>(7)));
  }
  {
    SensorInbox<int> box(1, 1);
    assert(box.push(SensorKind::imu, 1));
    assert(!box.push(SensorKind::imu, 2));
    assert(box.take().fault && box.faulted());
  }
  {
    SensorInbox<int> box(10000, 10000);
    std::atomic<int> done{0};
    std::thread a([&] { for(int i=0;i<10000;++i) assert(box.push(SensorKind::imu,i)); ++done; });
    std::thread b([&] { for(int i=0;i<10000;++i) assert(box.push(SensorKind::lidar,10000+i)); ++done; });
    int imu=0,lidar=0;
    auto drain=[&]{ auto batch=box.take(); assert(!batch.fault); for(auto & e:batch.events) { if(e.payload<10000) assert(e.payload==imu++); else assert(e.payload==10000+lidar++); } };
    while(done.load()!=2) { drain(); std::this_thread::yield(); }
    a.join(); b.join(); drain(); assert(imu==10000 && lidar==10000);
    box.fail(); assert(box.faulted() && box.take().fault);
  }
  {
    LatestPreview<std::unique_ptr<int>> box;
    assert(!box.put(std::make_unique<int>(1)));
    assert(box.put(std::make_unique<int>(2)));
    auto first=box.take(); assert(first && **first==2);
    assert(!box.put(std::make_unique<int>(3)));
    assert(**first==2);
    auto second=box.take(); assert(second && **second==3);
    assert(!box.take());
  }
  {
    LatestPreview<int> box;
    std::atomic<bool> done{false};
    std::thread producer([&]{ for(int i=0;i<10000;++i) box.put(i); done=true; });
    int last=-1;
    while(!done.load()) { if(auto value=box.take()) { assert(*value>last); last=*value; } }
    producer.join(); if(auto value=box.take()) { assert(*value>last); last=*value; }
    assert(last==9999);
  }
}
