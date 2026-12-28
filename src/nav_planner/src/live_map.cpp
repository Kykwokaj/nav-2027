#include "nav_planner/live_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace nav_planner {
namespace {

// m. One return fills a whole cell, so each side of a gap loses up to a cell and the noise.
constexpr double kResolution = 0.05;
constexpr double kWindow = 12.0;       // m, side of the square around the robot that is mapped
constexpr double kSlideDistance = 0.3; // m the robot moves before the window follows
constexpr double kMaxRange = 8.0;      // m
// Use one point per cube of this side. A wall close by returns thousands of points, and the slope
// filter compares each point with its neighbours.
constexpr double kPointSpacing = 0.05;  // m

/// Name of the cube around a point. It repeats every 3 km, far beyond the window.
int64_t cubeOf(const pcl::PointXYZI& p) {
  const auto part = [](double v) { return static_cast<int64_t>(std::floor(v / kPointSpacing)) & 0xffff; };
  return part(p.x) << 32 | part(p.y) << 16 | part(p.z);
}

YAML::Node config(const LiveMap::Params& p) {
  const double top = p.max_obstacle_height - p.lidar_height;
  // ROG-Map centres its boxes on the LiDAR. This one holds the ground and the highest obstacle.
  const double height = 2 * (std::max(p.lidar_height, top) + 0.3);

  YAML::Node c;
  c["resolution"] = kResolution;
  c["inflation_resolution"] = kResolution;
  c["inflation_step"] = 0;
  c["map_size"] = std::vector<double>{kWindow + 2, kWindow + 2, height + 2};
  c["map_sliding"]["enable"] = true;
  c["map_sliding"]["threshold"] = kSlideDistance;
  c["point_filt_num"] = 1;
  // These two are heights in odom. The height filter below does their job, so put them far away.
  c["virtual_ground_height"] = -100.0;
  c["virtual_ceil_height"] = 100.0;

  c["raycasting"]["enable"] = true;
  c["raycasting"]["ray_range"] = std::vector<double>{0.03, kMaxRange};
  c["raycasting"]["local_update_box"] = std::vector<double>{kWindow, kWindow, height};
  // RogMap_2D's values. One return marks a cell, and about nine rays through it clear it. Last
  // season's launch set no p_miss, and the default of 0.7 made such rays fill cells instead.
  c["raycasting"]["p_hit"] = 0.9;
  c["raycasting"]["p_miss"] = 0.45;
  c["raycasting"]["p_min"] = 0.12;
  c["raycasting"]["p_max"] = 0.97;
  c["raycasting"]["p_occ"] = 0.85;
  c["raycasting"]["p_free"] = 0.499;

  // Rays do not reach every marked cell again: the LiDAR sees nothing above 7 degrees, and the gimbal
  // blocks its view to one side. Without this, a person who walks past leaves marks for good.
  c["decay"]["enable"] = true;
  c["decay"]["keep_time"] = p.forget_after;
  c["decay"]["clear_time"] = p.forget_after + 0.1;
  c["decay"]["active_list_enable"] = true;

  // A return outside these heights is no obstacle, but its ray still clears cells.
  c["obstacle_height_filter"]["enable"] = true;
  c["obstacle_height_filter"]["odom_to_ground"] = p.lidar_height;
  c["obstacle_height_filter"]["ground_tolerance"] = p.min_obstacle_height;
  c["obstacle_height_filter"]["vehicle_height"] = p.max_obstacle_height;

  // A flat patch no steeper than max_ramp_deg is ground, however high it is.
  if (p.max_ramp_deg > 0.0) {
    c["slope_filter"]["enable"] = true;
    c["slope_filter"]["min_angle_deg"] = 0.0;
    c["slope_filter"]["max_angle_deg"] = p.max_ramp_deg;
    c["slope_filter"]["normal_radius"] = 0.3;
    c["slope_filter"]["min_neighbors"] = 8;
    c["slope_filter"]["max_plane_rms"] = 0.03;
    c["slope_filter"]["max_point_plane_distance"] = 0.05;
    c["slope_filter"]["min_tangent_ratio"] = 0.1;
  }

  // update() makes the distance field. ROG-Map's covers all heights and takes much longer.
  c["esdf"]["enable"] = false;
  c["projection"]["enable"] = false;

  YAML::Node root;
  root["rog_map"] = c;
  return root;
}

}  // namespace

LiveMap::LiveMap(const Params& params) : params_(params) {
  if (!(params.lidar_height > 0.0 && params.min_obstacle_height > 0.0 &&
        params.max_obstacle_height > params.min_obstacle_height)) {
    throw std::invalid_argument(
        "lidar_height and min_obstacle_height must be positive, and max_obstacle_height higher");
  }
  if (!(params.forget_after > 0.0)) throw std::invalid_argument("forget_after must be positive");
  cfg_ = rog_map::Config(yaml_loader::YamlLoader(config(params)), "rog_map");
  init();
}

bool LiveMap::update(const rog_map::PointCloud& cloud, const Eigen::Vector3d& base, double now) {
  rog_map::PointCloud points;
  points.reserve(cloud.size());
  std::unordered_set<int64_t> taken;
  taken.reserve(cloud.size());
  for (const auto& p : cloud) {
    // Returns from inside the robot's own disc are the robot.
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        std::hypot(p.x - base.x(), p.y - base.y()) < params_.robot_radius) {
      continue;
    }
    if (taken.insert(cubeOf(p)).second) points.push_back(p);
  }
  if (points.empty()) return false;

  const uint64_t frames = mapFrameCount();
  // What ROGMap::updateMap does, without its timing output on every call.
  const super_utils::Pose lidar{base + Eigen::Vector3d(0, 0, params_.lidar_height), Eigen::Quaterniond::Identity()};
  updateRobotState(lidar);
  setUpdateTime(now);
  updateProbMap(points, lidar);
  if (mapFrameCount() == frames) return false;

  flatten(base);
  return true;
}

void LiveMap::flatten(const Eigen::Vector3d& base) {
  const Eigen::Vector3d reach(kWindow / 2, kWindow / 2, 0);
  rog_map::Vec3i low, high;
  posToGlobalIndex(rog_map::Vec3f(base - reach + Eigen::Vector3d(0, 0, params_.min_obstacle_height)), low);
  posToGlobalIndex(rog_map::Vec3f(base + reach + Eigen::Vector3d(0, 0, params_.max_obstacle_height)), high);
  const GridInfo info{high.x() - low.x() + 1, high.y() - low.y() + 1, kResolution,
                      kResolution * low.head<2>().cast<double>()};
  std::vector<int8_t> occupancy(info.size(), 0);
  for (int y = 0; y < info.height; ++y) {
    for (int x = 0; x < info.width; ++x) {
      for (int z = low.z(); z <= high.z(); ++z) {
        if (!isOccupied(rog_map::Vec3i(low.x() + x, low.y() + y, z))) continue;
        occupancy[info.index({x, y})] = kOccupied;
        break;
      }
    }
  }
  field_ = distanceField(info, occupancy);
}

}  // namespace nav_planner
