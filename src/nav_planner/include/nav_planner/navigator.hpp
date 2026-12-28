#pragma once

#include <Eigen/Geometry>
#include <optional>
#include <vector>

#include "nav_planner/dstar_lite.hpp"
#include "nav_planner/grid.hpp"
#include "nav_planner/velocity_pid.hpp"

namespace nav_planner {

/// config/nav_planner.yaml explains each one. Metres, seconds, m/s, m/s^2.
struct Params {
  double robot_radius = 0.35;
  double safety_margin = 0.25;
  double max_speed = 1.5;
  double max_acceleration = 5.0;
  double braking_deceleration = 2.0;
  double latency = 0.2;
  double slow_down_distance = 2.0;
  double arrival_tolerance = 0.25;
  VelocityPid::Gains velocity;
};

enum class Status {
  kIdle,         // no map or no goal
  kDriving,
  kArrived,
  kOffMap,       // the robot is outside the map
  kGoalBlocked,  // no allowed place is within the arrival tolerance of the goal
  kUnreachable,
  kBoxedIn,      // the robot is too close to an obstacle, and no way out leads to the goal
};
const char* describe(Status status);

/// Map, planner and speed control, without ROS. Everything is in the map frame.
///
/// Cells within the robot's radius of an obstacle are forbidden. If the robot stands in one, it may
/// move only where its clearance does not drop, until it is out.
class Navigator {
 public:
  explicit Navigator(const Params& params);
  /// Change the tuning while driving. Throws std::invalid_argument and changes nothing if it is not valid.
  void setParams(const Params& params);

  void setMap(const GridInfo& info, const std::vector<int8_t>& occupancy);
  void setGoal(const Eigen::Vector2d& goal);
  /// Replace the live obstacles. `field` is in the odom frame.
  void setLive(const DistanceField& field, const Eigen::Isometry2d& odom_from_map);

  struct Step {
    Status status = Status::kIdle;
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    std::vector<Eigen::Vector2d> path;
  };
  /// One control step. `stamp` is the time of the position and the velocity.
  Step step(const Eigen::Vector2d& position, const Eigen::Vector2d& velocity, double stamp);
  /// Call instead of step() when the robot must stop, so that it starts again from rest.
  void stop() { pid_.reset(); }

  bool hasMap() const { return map_.has_value(); }
  const GridInfo& info() const { return map_->fixed.info; }
  float clearance(int index) const { return map_->clearance[index]; }
  /// For viewing: 0 is free, 100 is forbidden.
  std::vector<int8_t> costmap() const;

 private:
  struct Map {
    DistanceField fixed;           // from the map alone
    std::vector<float> clearance;  // with the live obstacles
    DStarLite search;
    std::vector<int> live;         // cells the live obstacles changed
  };

  float cellCost(float clearance) const;
  void setClearance(int index, float clearance);
  float clearanceAt(const Eigen::Vector2d& p) const;
  /// The least clearance the robot may have: its radius, or less while it is getting out.
  double requiredClearance(double here) const;
  /// Keep target_ allowed. The goal may be too close to an obstacle, but then any allowed place that
  /// counts as arrived will do.
  bool chooseTarget();
  bool plan(Cell start, double required, std::vector<Cell>& path);
  double freeDistance(const Eigen::Vector2d& from, const Eigen::Vector2d& direction, double length,
                      double required) const;
  double brakingDistance(double speed) const;
  Eigen::Vector2d brake(const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
                        double required) const;

  Params params_;
  std::optional<Map> map_;
  std::optional<Eigen::Vector2d> goal_;
  Eigen::Vector2d target_ = Eigen::Vector2d::Zero();  // where the path ends, at or near the goal
  bool arrived_ = false;
  VelocityPid pid_;
};

}  // namespace nav_planner
