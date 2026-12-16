// Conservative floor-supported 2D occupancy map from a mostly level PCD.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
namespace fs = std::filesystem;
namespace {
constexpr unsigned char kUnknown = 205, kFree = 254, kOccupied = 0;
constexpr size_t kMaxCells = 25000000;
struct Options {
  double resolution = 0.20;
  std::optional<double> floor_z;
  double floor_tolerance = 0.08;
  double obstacle_min = 0.10, obstacle_max = 2.0;
};
double number(const std::string &s) {
  size_t used = 0;
  double v = std::stod(s, &used);
  if (used != s.size() || !std::isfinite(v)) throw std::runtime_error("invalid number: " + s);
  return v;
}
bool finite_xyz(const pcl::PointXYZ &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
Options parse(int argc, char **argv) {
  if (argc < 3) throw std::runtime_error("usage: pcd_to_grid INPUT.pcd OUTPUT_DIRECTORY [RESOLUTION_METERS] [--floor-z Z] [--floor-tolerance M] [--obstacle-min-height M] [--obstacle-max-height M]");
  Options o;
  int i = 3;
  if (i < argc && std::string(argv[i]).rfind("--", 0) != 0) o.resolution = number(argv[i++]);
  while (i < argc) {
    const std::string key = argv[i++];
    if (i == argc) throw std::runtime_error("missing value for " + key);
    const double value = number(argv[i++]);
    if (key == "--floor-z") o.floor_z = value;
    else if (key == "--floor-tolerance") o.floor_tolerance = value;
    else if (key == "--obstacle-min-height") o.obstacle_min = value;
    else if (key == "--obstacle-max-height") o.obstacle_max = value;
    else throw std::runtime_error("unknown option: " + key);
  }
  if (o.resolution < 0.05 || o.resolution > 1.0 || o.floor_tolerance <= 0.0 ||
      o.obstacle_min <= o.floor_tolerance || o.obstacle_max <= o.obstacle_min)
    throw std::runtime_error("invalid resolution or height bands (require 0 < floor_tolerance < obstacle_min < obstacle_max)");
  return o;
}
}  // namespace
int main(int argc, char **argv) {
  try {
    const auto o = parse(argc, argv);
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile(argv[1], cloud) != 0 || cloud.empty()) throw std::runtime_error("could not load a nonempty PCD");
    std::vector<float> heights;
    heights.reserve(cloud.size());
    for (const auto &p : cloud) if (finite_xyz(p)) heights.push_back(p.z);
    if (heights.size() < 100) throw std::runtime_error("PCD has too few finite XYZ points");
    const size_t percentile = heights.size() / 10;
    std::nth_element(heights.begin(), heights.begin() + percentile, heights.end());
    const double floor_z = o.floor_z.value_or(heights[percentile]);
    double min_x = std::numeric_limits<double>::infinity(), min_y = min_x;
    double max_x = -min_x, max_y = -min_y;
    size_t floor_points = 0;
    for (const auto &p : cloud) {
      if (!finite_xyz(p)) continue;
      const double z = double(p.z) - floor_z;
      if (z < -o.floor_tolerance || z > o.obstacle_max) continue;
      min_x = std::min(min_x, double(p.x)); max_x = std::max(max_x, double(p.x));
      min_y = std::min(min_y, double(p.y)); max_y = std::max(max_y, double(p.y));
      if (std::abs(z) <= o.floor_tolerance) ++floor_points;
    }
    if (floor_points < 20) throw std::runtime_error("insufficient floor returns; inspect PCD or specify --floor-z");
    const double origin_x = std::floor(min_x / o.resolution) * o.resolution - 3 * o.resolution;
    const double origin_y = std::floor(min_y / o.resolution) * o.resolution - 3 * o.resolution;
    const double w = std::ceil((max_x - origin_x) / o.resolution) + 4;
    const double h = std::ceil((max_y - origin_y) / o.resolution) + 4;
    // Validate before integer conversion, including pathological PCD coordinates.
    if (!std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(w) || !std::isfinite(h) ||
        w <= 0 || h <= 0 || w > kMaxCells || h > kMaxCells || w * h > kMaxCells ||
        origin_x + o.resolution == origin_x || origin_y + o.resolution == origin_y)
      throw std::runtime_error("projected grid is empty, unrepresentable or too large");
    const int width = static_cast<int>(w), height = static_cast<int>(h);
    std::vector<unsigned char> cells(size_t(width) * height, kUnknown);
    auto index = [&](const pcl::PointXYZ &p) -> std::optional<size_t> {
      const double x = std::floor((double(p.x) - origin_x) / o.resolution);
      const double y = std::floor((double(p.y) - origin_y) / o.resolution);
      if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= width || y >= height) return std::nullopt;
      return size_t(y) * width + size_t(x);
    };
    // Floor returns are evidence only for their own cells; do not fill the
    // bounding rectangle or interpolate unknown space without visibility data.
    for (const auto &p : cloud) {
      if (!finite_xyz(p) || std::abs(double(p.z) - floor_z) > o.floor_tolerance) continue;
      if (const auto i = index(p)) cells[*i] = kFree;
    }
    const auto floor_cells = std::count(cells.begin(), cells.end(), kFree);
    if (floor_cells < 20) throw std::runtime_error("floor returns cover too few distinct grid cells");
    // Occupancy wins even if the same cell also contains floor returns.
    for (const auto &p : cloud) {
      if (!finite_xyz(p)) continue;
      const double z = double(p.z) - floor_z;
      if (z < o.obstacle_min || z > o.obstacle_max) continue;
      if (const auto i = index(p)) cells[*i] = kOccupied;
    }
    const auto free_cells = std::count(cells.begin(), cells.end(), kFree);
    const auto occupied_cells = std::count(cells.begin(), cells.end(), kOccupied);
    const auto unknown_cells = std::count(cells.begin(), cells.end(), kUnknown);
    const fs::path output(argv[2]);
    fs::create_directories(output);
    std::ofstream pgm(output / "map.pgm", std::ios::binary);
    if (!pgm) throw std::runtime_error("could not create map.pgm");
    pgm << "P5\n" << width << ' ' << height << "\n255\n";
    for (int y = height - 1; y >= 0; --y)
      pgm.write(reinterpret_cast<const char *>(cells.data() + size_t(y) * width), width);
    pgm.close();
    if (!pgm) throw std::runtime_error("map.pgm write failed");
    std::ofstream yaml(output / "map.yaml");
    if (!yaml) throw std::runtime_error("could not create map.yaml");
    yaml.precision(12);
    yaml << "image: map.pgm\nmode: trinary\nresolution: " << o.resolution
         << "\norigin: [" << origin_x << ", " << origin_y
         << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
    if (!yaml) throw std::runtime_error("map.yaml write failed");
    std::cout << "generated " << width << 'x' << height << " at " << o.resolution
              << " m/cell, floor_z=" << floor_z << (o.floor_z ? " (manual)" : " (10th percentile)")
              << ", floor_returns=" << floor_points << ", floor_cells=" << floor_cells
              << ", free=" << free_cells << ", occupied=" << occupied_cells << ", unknown=" << unknown_cells << '\n';
    std::cerr << "Inspect map before navigation: floor evidence is not proof of clearance; assumes mostly level ground.\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "pcd_to_grid: " << e.what() << '\n';
    return 1;
  }
}