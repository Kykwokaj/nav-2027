#pragma once

#include <Eigen/Core>
#include <chrono>

#include "nav_planner/grid.hpp"
#include "rog_map/rog_map.h"

namespace nav_planner {

/// ROG-Map around the robot, fed with registered clouds in the odom frame. Heights are above the
/// ground under base_link, so the height of odom's origin does not matter.
///
/// ROG-Map allows one instance in a process.
class LiveMap : private rog_map::ROGMap {
 public:
  struct Params {
    double lidar_height = 0.5;
    double min_obstacle_height = 0.15;
    double max_obstacle_height = 0.8;
    double max_ramp_deg = 15.0;
    double forget_after = 5.0;
    double robot_radius = 0.35;
  };

  explicit LiveMap(const Params& params);

  /// `base` is base_link in odom, on the ground. `now` is in seconds, on any clock that does not go
  /// back. False when no point was usable.
  bool update(const rog_map::PointCloud& cloud, const Eigen::Vector3d& base, double now = steadyNow());

  /// Returns closer to base_link than this are the robot itself.
  void setRobotRadius(double radius) { params_.robot_radius = radius; }

  /// Distance to the nearest obstacle, in the odom frame.
  const DistanceField& field() const { return field_; }

 private:
  static double steadyNow() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  const double getSystemWalltimeNow() override { return steadyNow(); }

  /// Make the distance field from the cells at obstacle height around `base`.
  void flatten(const Eigen::Vector3d& base);

  Params params_;
  DistanceField field_;
};

}  // namespace nav_planner
