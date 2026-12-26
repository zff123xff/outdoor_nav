#pragma once
#include "voxel_block.hpp"
#include <filesystem>
#include <fstream>
#include <future>
#include <list>
#include <memory>
#include <optional>
#include <system_error>

namespace incremental_map {
namespace fs = std::filesystem;
// Session-private index. Empty overlay entries are tombstones, not cache misses.
// All public methods are called by one serialized owner. Only the one pending
// immutable block write runs on another thread. A failed write remains pinned.
class BlockCache {
  struct Entry { size_t count=0; bool on_disk=false; std::optional<Point> sample; };
  struct Resident {
    std::shared_ptr<Block> block;
    bool dirty;
    std::list<Key>::iterator lru;
  };
  struct Pending {
    Key key;
    std::shared_ptr<Block> block;
    std::future<void> write;
  };
  fs::path dir_;
  Lattice lattice_;
  size_t budget_, high_, low_, resident_bytes_=0;
  std::map<Key,Entry,KeyLess> index_;
  std::map<Key,Resident,KeyLess> resident_;
  std::list<Key> lru_;
  std::optional<Pending> pending_;
  std::string fault_;
  // Conservative accounting for std::map nodes, allocator and block metadata.
  // Not an RSS guarantee: the index and visitor scratch blocks are separate.
  static size_t bytes(size_t count) { return 512+96*count; }
  static size_t watermark(size_t budget,double fraction) {
    if (!std::isfinite(fraction)||fraction<=0||fraction>1)
      throw std::invalid_argument("invalid cache watermark");
    return static_cast<size_t>(budget*fraction);
  }
  fs::path file(Key k) const { return dir_/lattice_.name(k); }
  void check() const { if (!fault_.empty()) throw std::runtime_error(fault_); }
  static void write_block(const fs::path &path, const Block &b) {
    const auto tmp=path.string()+".tmp";
    std::ofstream f(tmp,std::ios::binary|std::ios::trunc);
    const uint64_t magic=0x314b4c424f49564cULL, n=b.size();
    f.write(reinterpret_cast<const char*>(&magic),sizeof(magic));
    f.write(reinterpret_cast<const char*>(&n),sizeof(n));
    for (auto &v:b) {
      f.write(reinterpret_cast<const char*>(&v.first),sizeof(v.first));
      f.write(reinterpret_cast<const char*>(&v.second),sizeof(v.second));
    }
    f.close();
    if (!f) throw std::runtime_error("block write failed: "+path.string());
    fs::rename(tmp,path); // atomic replacement in the same directory
  }
  void finish(bool wait) {
    check();
    if (!pending_) return;
    if (!wait && pending_->write.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
    try { pending_->write.get(); }
    catch (const std::exception &e) {
      fault_=std::string("incremental cache write failed: ")+e.what();
      throw std::runtime_error(fault_);
    }
    index_.at(pending_->key).on_disk=true;
    resident_bytes_-=bytes(pending_->block->size());
    pending_.reset();
  }
  void evict(Key key) {
    auto it=resident_.find(key);
    if (it->second.dirty) {
      finish(true);
      auto block=it->second.block;
      auto path=file(key);
      auto future=std::async(std::launch::async,[block,path]{write_block(path,*block);});
      pending_.emplace(Pending{key,std::move(block),std::move(future)});
    } else {
      resident_bytes_-=bytes(it->second.block->size());
    }
    lru_.erase(it->second.lru);
    resident_.erase(it);
  }
  void make_room(size_t extra, const Key *pin=nullptr) {
    check(); finish(false);
    if (extra>budget_) throw std::runtime_error("single cache allocation exceeds budget");
    if (resident_bytes_<=high_ && extra<=high_-resident_bytes_) return;
    while (resident_bytes_>low_ || extra>high_ - std::min(high_,resident_bytes_)) {
      auto it=lru_.rbegin();
      while(it!=lru_.rend() && pin && *it==*pin) ++it;
      if (it==lru_.rend()) {
        if (pending_) { finish(true); continue; }
        break;
      }
      const Key key=*it;
      evict(key);
      // A dirty write may run concurrently with computation if enough space remains.
      if (resident_bytes_+extra>budget_ && pending_) finish(true);
    }
    if (resident_bytes_>budget_-extra) throw std::runtime_error("pinned cache exceeds budget");
  }
  void touch(typename std::map<Key,Resident,KeyLess>::iterator it) {
    lru_.splice(lru_.begin(),lru_,it->second.lru);
  }
  Block read_disk(Key k, size_t count) const {
    std::ifstream f(file(k),std::ios::binary);
    uint64_t magic=0,n=0;
    f.read(reinterpret_cast<char*>(&magic),sizeof(magic));
    f.read(reinterpret_cast<char*>(&n),sizeof(n));
    if (!f || magic!=0x314b4c424f49564cULL || n!=count || n>lattice_.capacity())
      throw std::runtime_error("invalid cache block: "+file(k).string());
    Block b;
    for(uint64_t i=0;i<n;++i){
      uint32_t slot; Point p; Key v{};
      f.read(reinterpret_cast<char*>(&slot),sizeof(slot));
      f.read(reinterpret_cast<char*>(&p),sizeof(p));
      if(!f || !lattice_.key(p.xyz(),v) || !(lattice_.block(v)==k) ||
         lattice_.slot(v)!=slot || !std::isfinite(p.intensity) || !b.emplace(slot,p).second)
        throw std::runtime_error("invalid cache voxel: "+file(k).string());
    }
    if(f.peek()!=std::char_traits<char>::eof()) throw std::runtime_error("trailing cache data");
    return b;
  }
  Resident &load(Key k) {
    check();
    if(pending_ && pending_->key==k) finish(true);
    auto it=resident_.find(k);
    if(it!=resident_.end()){touch(it);return it->second;}
    const auto record=index_.find(k);
    const size_t count=record==index_.end()?0:record->second.count;
    make_room(bytes(count));
    auto b=std::make_shared<Block>();
    if(record!=index_.end() && record->second.on_disk) *b=read_disk(k,count);
    else if(count) throw std::runtime_error("missing cache data");
    lru_.push_front(k);
    try {
      it=resident_.emplace(k,Resident{std::move(b),false,lru_.begin()}).first;
    } catch(...) {lru_.pop_front();throw;}
    resident_bytes_+=bytes(count);
    return it->second;
  }
 public:
  BlockCache(fs::path dir,Lattice lattice,size_t budget,double high,double low):
      dir_(std::move(dir)),lattice_(lattice),budget_(budget),
      high_(watermark(budget,high)),low_(watermark(budget,low)){
    if(!std::isfinite(high)||!std::isfinite(low)||low<=0||low>=high||high>1||
      budget<bytes(1)) throw std::invalid_argument("invalid block cache budget");
    if(!fs::create_directory(dir_)) throw std::runtime_error("cache already exists: "+dir_.string());
  }
  ~BlockCache(){ if(pending_ && pending_->write.valid()) pending_->write.wait(); }
  bool has(Key k) const {return index_.count(k)!=0;}
  size_t count(Key k) const {auto i=index_.find(k);return i==index_.end()?0:i->second.count;}
  const auto &index() const {return index_;}
  size_t bytes_resident() const {return resident_bytes_;}
  size_t resident_blocks() const {return resident_.size()+bool(pending_);}
  std::optional<Point> sample(Key k) const {return index_.at(k).sample;}
  bool resident(Key k) const {return resident_.count(k)||(pending_&&pending_->key==k);}
  bool contains(Key k,uint32_t slot){
    return has(k) && count(k) && load(k).block->count(slot);
  }
  void set(Key k,uint32_t slot,Point p){
    Key vk{};
    if(!lattice_.key(p.xyz(),vk)||!(lattice_.block(vk)==k)||lattice_.slot(vk)!=slot||!std::isfinite(p.intensity))
      throw std::invalid_argument("point does not match cache voxel");
    auto &r=load(k);
    auto &entry=index_[k];
    if(!r.block->count(slot)){
      make_room(96,&k);
      r.block->emplace(slot,p);
      resident_bytes_+=96;
    } else r.block->at(slot)=p;
    entry.count=r.block->size();entry.sample=r.block->begin()->second;r.dirty=true;
  }
  void erase(Key k,uint32_t slot){
    if(!has(k)||!count(k))return;
    auto &r=load(k);
    if(r.block->erase(slot)){
      resident_bytes_-=96;auto &entry=index_.at(k);entry.count=r.block->size();
      entry.sample=r.block->empty()?std::optional<Point>{}:std::optional<Point>{r.block->begin()->second};
      r.dirty=true;
      // Empty geometry is reclaimed immediately. Keep its index tombstone
      // (and overwrite any earlier disk version) so the prior cannot reappear.
      if(r.block->empty()){evict(k);}
    }
  }
  // Does not affect LRU. At most one disk scratch block; caller consumes
  // immediately. No reference survives the visitor invocation.
  template<class Visitor> void visit(Key k,Visitor visit){
    check();
    auto i=index_.find(k);if(i==index_.end()||!i->second.count)return;
    if(pending_&&pending_->key==k){visit(*pending_->block);return;}
    auto r=resident_.find(k);
    if(r!=resident_.end()){visit(*r->second.block);return;}
    if(!i->second.on_disk)throw std::runtime_error("missing cache block");
    const auto b=read_disk(k,i->second.count);visit(b);
  }
  template<class Visitor> void visit_cached(Key k,Visitor visit){
    if(has(k)&&count(k))visit(*load(k).block);
  }
  void clone_from(BlockCache &source,Key k){
    if(has(k)) return;
    // Clone lazily only on first write. An empty source still creates a tombstone.
    source.visit(k,[&](const Block &b){
      for(auto &v:b)set(k,v.first,v.second);
    });
    if(!has(k)){ auto &r=load(k);index_[k]={0,false,std::nullopt};r.dirty=true; }
  }
  void flush(){
    while(!lru_.empty())evict(lru_.back());
    finish(true);
  }
};
}
