#pragma once

#include <Eigen/Core>

namespace nav_planner {

/// Feedforward and PID on the measured velocity, with an acceleration limit. It works in the map
/// frame, so its memory stays right while base_link turns with the gimbal.
class VelocityPid {
 public:
  struct Gains {
    double p = 0.0;
    double i = 0.0;
    double d = 0.0;
  };

  VelocityPid(Gains gains, double max_speed, double max_acceleration);
  /// Change the tuning without a jump in the output.
  void tune(Gains gains, double max_speed, double max_acceleration);

  /// `stamp` is the time of `measured` in seconds. With no newer measurement the last output holds.
  Eigen::Vector2d update(const Eigen::Vector2d& desired, const Eigen::Vector2d& measured,
                         double stamp);
  /// Tell the controller what was really sent, when the braking check lowered its output.
  void setOutput(const Eigen::Vector2d& output) { output_ = output; }
  void reset();

 private:
  Gains gains_;
  double max_speed_;
  double max_acceleration_;
  bool running_ = false;
  double stamp_ = 0.0;
  Eigen::Vector2d output_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d integral_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d error_ = Eigen::Vector2d::Zero();
};

}  // namespace nav_planner
