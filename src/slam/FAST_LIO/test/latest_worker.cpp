#include "latest_worker.hpp"
#include <cassert>
#include <chrono>
#include <future>
#include <memory>
#include <vector>
using W=nav_async::LatestWorker<std::unique_ptr<int>>;
int main() {
  W w;
  assert(w.offer(std::make_unique<int>(0))==W::Offer::closed);
  std::promise<void> entered, release, delivered;
  auto release_f=release.get_future(); auto entered_f=entered.get_future(); auto delivered_f=delivered.get_future();
  std::vector<int> results;
  w.start([&](std::unique_ptr<int> item){
    results.push_back(*item);
    if(*item==1){entered.set_value();release_f.wait();}
    if(*item==10001)delivered.set_value();
  });
  assert(w.offer(std::make_unique<int>(1))==W::Offer::accepted);
  assert(entered_f.wait_for(std::chrono::seconds(2))==std::future_status::ready);
  assert(w.offer(std::make_unique<int>(2))==W::Offer::accepted);
  for(int i=3;i<=10000;++i)assert(w.offer(std::make_unique<int>(i))==W::Offer::replaced);
  w.clear();
  assert(w.offer(std::make_unique<int>(10001))==W::Offer::accepted);
  release.set_value();
  assert(delivered_f.wait_for(std::chrono::seconds(2))==std::future_status::ready);
  w.stop();
  assert((results==std::vector<int>{1,10001}));
  assert(w.offer(std::make_unique<int>(0))==W::Offer::closed);
  std::promise<void> restarted; auto restart_f=restarted.get_future();
  w.start([&](std::unique_ptr<int> item){assert(*item==9);restarted.set_value();throw 1;});
  w.offer(std::make_unique<int>(9));
  assert(restart_f.wait_for(std::chrono::seconds(2))==std::future_status::ready);
  w.stop();assert(w.errors()==1);
}
