#include "exact_crop_index.hpp"
#include <cassert>
#include <limits>
#include <random>
#include <vector>

struct Point { float x, y, z; };
using Cloud = std::vector<Point>;
using Indices = std::vector<int>;

static Indices reference(const Cloud &cloud, float xmin, float xmax, float ymin,
                         float ymax, float zmin, float zmax) {
  Indices out;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const auto &p = cloud[i];
    if (p.x >= xmin && p.x <= xmax && p.y >= ymin && p.y <= ymax &&
        p.z >= zmin && p.z <= zmax) out.push_back(static_cast<int>(i));
  }
  return out;
}

int main() {
  lio_backend::ExactCropIndex<int> index;
  Cloud cloud{{1, 1, 1}, {-1, -1, -1}, {0, 0, 0}, {1, -1, 1}, {2, 0, 0}};
  std::mt19937 rng(42);
  std::uniform_real_distribution<float> point(-100.f, 100.f);
  for (int i = 0; i < 20000; ++i) cloud.push_back({point(rng), point(rng), point(rng)});
  index.reset(cloud);
  Indices out;
  assert(index.query(cloud, -1, 1, -1, 1, -1, 1, out));
  assert(out == reference(cloud, -1, 1, -1, 1, -1, 1));
  for (int i = 0; i < 300; ++i) {
    const float x = point(rng), y = point(rng), z = point(rng);
    const float r = static_cast<float>(i % 40);
    assert(index.query(cloud, x-r, x+r, y-r, y+r, z-r, z+r, out));
    assert(out == reference(cloud, x-r, x+r, y-r, y+r, z-r, z+r));
  }
  assert(!index.query(cloud, 1, -1, -1, 1, -1, 1, out));
  cloud = {{5, 5, 5}, {0, 0, 0}};
  index.reset(cloud);
  assert(index.query(cloud, -1, 1, -1, 1, -1, 1, out));
  assert(out == Indices{1});
  cloud[0].x = std::numeric_limits<float>::quiet_NaN();
  index.reset(cloud);
  assert(!index.query(cloud, -1, 1, -1, 1, -1, 1, out));
  cloud.clear();
  index.reset(cloud);
  assert(index.query(cloud, -1, 1, -1, 1, -1, 1, out) && out.empty());
}
