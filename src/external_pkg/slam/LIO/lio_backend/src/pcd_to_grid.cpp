// Conservative floor-supported 2D occupancy map from an existing indoor PCD.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;

int main(int argc, char **argv)
{
  try {
    if (argc != 3 && argc != 4) {
      throw std::runtime_error("usage: pcd_to_grid INPUT.pcd OUTPUT_DIRECTORY [RESOLUTION_METERS]");
    }
    const double resolution = argc == 4 ? std::stod(argv[3]) : 0.20;
    if (!std::isfinite(resolution) || resolution < 0.05 || resolution > 1.0) {
      throw std::runtime_error("resolution must be between 0.05 and 1.0 m");
    }
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile(argv[1], cloud) != 0 || cloud.empty()) {
      throw std::runtime_error("could not load a nonempty PCD");
    }
    std::vector<float> heights;
    heights.reserve(cloud.size());
    for (const auto &point : cloud) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        heights.push_back(point.z);
      }
    }
    if (heights.size() < 100) {
      throw std::runtime_error("PCD has too few finite XYZ points");
    }
    // A low percentile is robust to isolated points below the floor. This
    // assumes a mostly level indoor floor; inspect the resulting map before use.
    const size_t percentile = heights.size() / 10;
    std::nth_element(heights.begin(), heights.begin() + percentile, heights.end());
    const double floor_z = heights[percentile];
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -min_x;
    double max_y = -min_y;
    size_t floor_points = 0;
    for (const auto &point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      if (point.z < floor_z - 0.15 || point.z > floor_z + 2.0) continue;
      min_x = std::min(min_x, double(point.x)); max_x = std::max(max_x, double(point.x));
      min_y = std::min(min_y, double(point.y)); max_y = std::max(max_y, double(point.y));
      if (std::abs(point.z - floor_z) <= 0.15) ++floor_points;
    }
    if (floor_points < 20) {
      throw std::runtime_error("PCD has insufficient floor returns to infer safe free space");
    }
    const double origin_x = std::floor(min_x / resolution) * resolution - 3 * resolution;
    const double origin_y = std::floor(min_y / resolution) * resolution - 3 * resolution;
    const int width = int(std::ceil((max_x - origin_x) / resolution)) + 4;
    const int height = int(std::ceil((max_y - origin_y) / resolution)) + 4;
    if (width <= 0 || height <= 0 || static_cast<int64_t>(width) * height > 25000000) {
      throw std::runtime_error("projected grid is empty or too large");
    }
    std::vector<unsigned char> cells(size_t(width) * height, 205); // unknown
    std::vector<unsigned char> observed_floor(size_t(width) * height, 0);
    auto index = [&](const pcl::PointXYZ &p) {
      return std::pair<int, int>(int(std::floor((p.x - origin_x) / resolution)),
                                 int(std::floor((p.y - origin_y) / resolution)));
    };
    // Floor returns support free space. One-cell expansion closes small scan
    // gaps; unknown elsewhere remains impassable in the global planner.
    for (const auto &point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
          std::abs(point.z - floor_z) > 0.15) continue;
      const auto [x, y] = index(point);
      if (x >= 0 && x < width && y >= 0 && y < height) {
        observed_floor[size_t(y) * width + x] = 1;
      }
      for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        const int nx = x + dx, ny = y + dy;
        if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
          cells[size_t(ny) * width + nx] = 254;
        }
      }
    }
    if (std::count(observed_floor.begin(), observed_floor.end(), 1) < 20) {
      throw std::runtime_error("PCD floor returns cover too few distinct grid cells");
    }
    // Obstacle evidence wins over floor evidence and expansion.
    for (const auto &point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
          point.z < floor_z + 0.25 || point.z > floor_z + 2.0) continue;
      const auto [x, y] = index(point);
      if (x >= 0 && x < width && y >= 0 && y < height) cells[size_t(y) * width + x] = 0;
    }
    const fs::path output(argv[2]);
    fs::create_directories(output);
    std::ofstream pgm(output / "map.pgm", std::ios::binary);
    if (!pgm) throw std::runtime_error("could not create map.pgm");
    pgm << "P5\n" << width << ' ' << height << "\n255\n";
    for (int y = height - 1; y >= 0; --y) {
      pgm.write(reinterpret_cast<const char *>(cells.data() + size_t(y) * width), width);
    }
    pgm.close();
    std::ofstream yaml(output / "map.yaml");
    if (!yaml || !pgm) throw std::runtime_error("map.pgm write failed");
    yaml.precision(12);
    yaml << "image: map.pgm\nmode: trinary\nresolution: " << resolution
         << "\norigin: [" << origin_x << ", " << origin_y
         << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
    if (!yaml) throw std::runtime_error("map.yaml write failed");
    std::cout << "generated " << width << "x" << height << " grid at " << resolution
              << " m/cell, estimated floor z=" << floor_z << " from " << floor_points
              << " floor returns\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "pcd_to_grid: " << error.what() << '\n';
    return 1;
  }
}
