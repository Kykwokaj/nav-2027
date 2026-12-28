#include "nav_planner/velocity_pid.hpp"

#include <algorithm>
#include <cmath>

namespace nav_planner {
namespace {

// Last season's tuning.
constexpr double kFeedforward = 0.9;
constexpr double kIntegralLimit = 0.8;  // m, on each axis
constexpr double kDeadband = 0.01;      // m/s
// A longer gap between two measurements counts as this one, so one late sample cannot cause a jump.
constexpr double kMaxPeriod = 0.2;  // s

Eigen::Vector2d limited(const Eigen::Vector2d& v, double length) {
  const double norm = v.norm();
  return norm > length ? Eigen::Vector2d(v * (length / norm)) : v;
}

}  // namespace

VelocityPid::VelocityPid(Gains gains, double max_speed, double max_acceleration)
    : gains_(gains), max_speed_(max_speed), max_acceleration_(max_acceleration) {}

void VelocityPid::tune(Gains gains, double max_speed, double max_acceleration) {
  gains_ = gains;
  max_speed_ = max_speed;
  max_acceleration_ = max_acceleration;
}

void VelocityPid::reset() {
  running_ = false;
  output_.setZero();
  integral_.setZero();
}

Eigen::Vector2d VelocityPid::update(const Eigen::Vector2d& desired,
                                    const Eigen::Vector2d& measured, double stamp) {
  const Eigen::Vector2d error = desired - measured;
  if (!running_) {
    // Start from the speed the robot has. Last season's first command after a stop had no limit.
    running_ = true;
    stamp_ = stamp;
    error_ = error;
    output_ = limited(measured, max_speed_);
    return output_;
  }
  if (stamp <= stamp_) return output_;
  const double dt = std::min(stamp - stamp_, kMaxPeriod);
  stamp_ = stamp;

  Eigen::Vector2d wanted;
  for (int axis = 0; axis < 2; ++axis) {
    const double e = std::abs(error[axis]) < kDeadband ? 0.0 : error[axis];
    integral_[axis] = std::clamp(integral_[axis] + e * dt, -kIntegralLimit, kIntegralLimit);
    double derivative = (error[axis] - error_[axis]) / dt;
    if (std::abs(error[axis]) < kDeadband && std::abs(error_[axis]) < kDeadband) derivative = 0.0;
    wanted[axis] = kFeedforward * desired[axis] + gains_.p * e + gains_.i * integral_[axis] +
                   gains_.d * derivative;
  }
  error_ = error;
  wanted = limited(wanted, max_speed_);
  output_ += limited(wanted - output_, max_acceleration_ * dt);
  return output_;
}

}  // namespace nav_planner
