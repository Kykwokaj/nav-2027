#pragma once

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <vector>

namespace nav_planner {

struct Cell {
  int x = 0;
  int y = 0;
  bool operator==(const Cell& other) const { return x == other.x && y == other.y; }
};

/// Shape and place of an axis-aligned grid. `origin` is the outer corner of cell (0, 0).
struct GridInfo {
  int width = 0;
  int height = 0;
  double resolution = 0.0;
  Eigen::Vector2d origin = Eigen::Vector2d::Zero();

  int size() const { return width * height; }
  bool contains(Cell c) const { return c.x >= 0 && c.x < width && c.y >= 0 && c.y < height; }
  int index(Cell c) const { return c.y * width + c.x; }
  Cell cell(int index) const { return {index % width, index / width}; }
  Cell cellAt(const Eigen::Vector2d& p) const {
    return {static_cast<int>(std::floor((p.x() - origin.x()) / resolution)),
            static_cast<int>(std::floor((p.y() - origin.y()) / resolution))};
  }
  Eigen::Vector2d center(Cell c) const {
    return origin + resolution * Eigen::Vector2d(c.x + 0.5, c.y + 0.5);
  }
};

/// Distance from each cell to the nearest obstacle, in metres. 0 inside an obstacle.
struct DistanceField {
  GridInfo info;
  std::vector<float> distance;
};

/// Exact Euclidean distance field of the cells whose occupancy is `kOccupied` or more.
/// Half a cell is taken off, because the obstacle may fill its cell up to the edge.
constexpr int8_t kOccupied = 65;
DistanceField distanceField(const GridInfo& info, const std::vector<int8_t>& occupancy);

}  // namespace nav_planner
