#include "nav_planner/grid.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace nav_planner {
namespace {

// Squared distance transform of one row or column (Felzenszwalb and Huttenlocher, 2012).
void transformLine(const std::vector<double>& f, int n, std::vector<double>& out,
                   std::vector<int>& vertex, std::vector<double>& boundary) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  int k = -1;
  for (int q = 0; q < n; ++q) {
    if (f[q] == kInf) continue;
    double s = -kInf;
    while (k >= 0) {
      const int v = vertex[k];
      s = ((f[q] + double(q) * q) - (f[v] + double(v) * v)) / (2.0 * (q - v));
      if (s > boundary[k]) break;
      --k;
    }
    if (k < 0) s = -kInf;
    vertex[++k] = q;
    boundary[k] = s;
  }
  if (k < 0) {
    std::fill(out.begin(), out.begin() + n, kInf);
    return;
  }
  const int last = k;
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (k < last && boundary[k + 1] < q) ++k;
    const double d = q - vertex[k];
    out[q] = d * d + f[vertex[k]];
  }
}

}  // namespace

DistanceField distanceField(const GridInfo& info, const std::vector<int8_t>& occupancy) {
  if (info.width <= 0 || info.height <= 0 || !(info.resolution > 0.0) ||
      occupancy.size() != static_cast<size_t>(info.size())) {
    throw std::invalid_argument("the map's size does not match its data");
  }
  const int longest = std::max(info.width, info.height);
  std::vector<double> line(longest), out(longest), boundary(longest);
  std::vector<int> vertex(longest);
  std::vector<double> squared(info.size());

  for (int y = 0; y < info.height; ++y) {
    for (int x = 0; x < info.width; ++x) {
      line[x] = occupancy[info.index({x, y})] >= kOccupied
                    ? 0.0
                    : std::numeric_limits<double>::infinity();
    }
    transformLine(line, info.width, out, vertex, boundary);
    for (int x = 0; x < info.width; ++x) squared[info.index({x, y})] = out[x];
  }

  DistanceField field{info, std::vector<float>(info.size())};
  for (int x = 0; x < info.width; ++x) {
    for (int y = 0; y < info.height; ++y) line[y] = squared[info.index({x, y})];
    transformLine(line, info.height, out, vertex, boundary);
    for (int y = 0; y < info.height; ++y) {
      const double cells = std::sqrt(out[y]);
      field.distance[info.index({x, y})] =
          static_cast<float>(std::max(0.0, (cells - 0.5) * info.resolution));
    }
  }
  return field;
}

}  // namespace nav_planner
