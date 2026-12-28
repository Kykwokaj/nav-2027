// Time LiveMap::update on recorded clouds. usage: NAME clouds.bin scans_per_update max_ramp_deg [range]
#include <chrono>
#include <cstdio>
#include <fstream>
#include <algorithm>
#include "nav_planner/live_map.hpp"
int main(int argc, char** argv) {
  std::ifstream f(argv[1], std::ios::binary); const int scans = std::atoi(argv[2]);
  nav_planner::LiveMap::Params p; p.lidar_height = 0.48; p.min_obstacle_height = 0.15; p.max_obstacle_height = 0.8; p.max_ramp_deg = std::atof(argv[3]); p.forget_after = 5.0; p.robot_radius = 0.35;
  nav_planner::LiveMap map(p); std::vector<double> ms; double points = 0; rog_map::PointCloud cloud; int have = 0; long cells = 0;
  double h[5]; while (f.read((char*)h, sizeof h)) {  // time, base x y z, number of points
    std::vector<float> x(3 * size_t(h[4])); f.read((char*)x.data(), 4 * x.size());
    for (size_t i = 0; i < x.size(); i += 3) { pcl::PointXYZI q; q.x = x[i]; q.y = x[i + 1]; q.z = x[i + 2]; cloud.push_back(q); }
    if (++have < scans) continue;
    points += cloud.size(); const auto a = std::chrono::steady_clock::now(); map.update(cloud, {h[1], h[2], h[3]}, h[0]);
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count()); cloud.clear(); have = 0;
    for (float d : map.field().distance) cells += d <= 0;
  }
  const double updates = ms.size(); std::sort(ms.begin(), ms.end());
  printf("%-46s updates %4.0f points %6.0f  ms p50 %5.1f p95 %5.1f max %5.1f  occupied cells %6.0f\n", argv[0], updates, points / updates, ms[ms.size() / 2], ms[ms.size() * 95 / 100], ms.back(), cells / updates);
}
