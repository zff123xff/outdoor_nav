#pragma once
#include "voxel_ray_evidence.hpp"
#include <map>
#include <string>

namespace incremental_map {
using Key = voxel_ray_evidence::Key;
using Vec3 = voxel_ray_evidence::Vec3;
struct KeyLess {
  bool operator()(const Key &a, const Key &b) const {
    if (a.x != b.x) return a.x < b.x;
    if (a.y != b.y) return a.y < b.y;
    return a.z < b.z;
  }
};
struct Point {
  float x, y, z, intensity;
  Vec3 xyz() const { return {x,y,z}; }
};
static_assert(sizeof(Point) == 16, "PCD XYZI needs four packed floats");
using Block = std::map<uint32_t, Point>;
class Lattice {
  double leaf_;
  int32_t side_;
  static int32_t floor_div(int32_t a, int32_t b) {
    const int32_t q = a / b, r = a % b;
    return q - (r < 0);
  }
 public:
  Lattice(double leaf, double block_m) : leaf_(leaf) {
    const double n = block_m / leaf;
    if (!std::isfinite(leaf) || leaf < .05 || leaf > 2. ||
        !std::isfinite(n) || n < 1 || n > 200 || std::abs(n-std::round(n)) > 1e-8)
      throw std::invalid_argument("block size must be an integer multiple of voxel size (1..200 voxels)");
    side_ = static_cast<int32_t>(std::round(n));
  }
  double leaf() const { return leaf_; }
  size_t capacity() const { return size_t(side_)*side_*side_; }
  bool key(const Vec3 &p, Key &k) const { return voxel_ray_evidence::key_of(p, leaf_, k); }
  Key block(const Key &k) const {
    return {floor_div(k.x,side_),floor_div(k.y,side_),floor_div(k.z,side_)};
  }
  uint32_t slot(const Key &k) const {
    const auto b = block(k);
    return static_cast<uint32_t>(((k.x-b.x*side_)*side_+(k.y-b.y*side_))*side_+(k.z-b.z*side_));
  }
  bool in(const Vec3 &p, const Vec3 &lo, const Vec3 &hi) const {
    for (int i=0;i<3;++i) if (p[i]<lo[i] || p[i]>hi[i]) return false;
    return true;
  }
  std::string name(const Key &k) const {
    return std::to_string(k.x)+"_"+std::to_string(k.y)+"_"+std::to_string(k.z)+".blk";
  }
};
}
