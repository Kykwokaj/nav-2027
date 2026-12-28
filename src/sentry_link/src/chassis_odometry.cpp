#include "chassis_odometry.hpp"

#include <algorithm>
#include <cmath>

namespace sentry_link
{
namespace
{
double wrap(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}
}  // namespace

BodyOdometry baseFromImu(const BodyOdometry& imu, double yaw_rad, double yaw_rate_radps, const Extrinsics& e)
{
  const Eigen::Matrix3d r_imu = imu.orientation.normalized().toRotationMatrix();
  const Eigen::Matrix3d r_gimbal = r_imu * e.imu_rotation_in_gimbal.transpose();
  const Eigen::Matrix3d r_chassis = r_gimbal * Eigen::AngleAxisd(-yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  // From the yaw axis to the IMU, and from the chassis centre to the yaw axis.
  const Eigen::Vector3d imu_offset = r_gimbal * e.imu_in_gimbal;
  const Eigen::Vector3d axis_offset = r_chassis * e.yaw_axis_in_chassis;

  // The gimbal turns with the IMU; the chassis turns like the gimbal less the yaw joint's own rate.
  const Eigen::Vector3d omega_gimbal = r_imu * imu.angular;
  const Eigen::Vector3d omega_chassis = omega_gimbal - yaw_rate_radps * r_gimbal.col(2);
  const Eigen::Vector3d linear_odom =
    r_imu * imu.linear - omega_gimbal.cross(imu_offset) - omega_chassis.cross(axis_offset);

  BodyOdometry base;
  base.position = imu.position - imu_offset - axis_offset;
  base.orientation = Eigen::Quaterniond(r_gimbal).normalized();
  base.linear = r_gimbal.transpose() * linear_odom;
  base.angular = r_gimbal.transpose() * omega_gimbal;
  return base;
}

void YawHistory::add(const Sample& sample)
{
  // The stamps come through a clock offset re-estimated every 40 ms, so neighbours can step back by
  // a few milliseconds; such a sample is dropped. Only a step back longer than the kept history
  // means a restarted source, whose old history no longer applies.
  if (!samples_.empty() && sample.stamp_ns <= samples_.back().stamp_ns) {
    if (samples_.back().stamp_ns - sample.stamp_ns < kKeepNs) return;
    samples_.clear();
  }
  samples_.push_back(sample);
  while (samples_.front().stamp_ns < sample.stamp_ns - kKeepNs) samples_.pop_front();
}

std::optional<YawHistory::Sample> YawHistory::at(int64_t stamp_ns, int64_t max_age_ns) const
{
  if (samples_.empty() || stamp_ns < samples_.front().stamp_ns) return std::nullopt;
  const auto& newest = samples_.back();
  if (stamp_ns >= newest.stamp_ns) {
    const int64_t age_ns = stamp_ns - newest.stamp_ns;
    if (age_ns > max_age_ns) return std::nullopt;
    return Sample{stamp_ns, wrap(newest.yaw_rad + newest.yaw_rate_radps * static_cast<double>(age_ns) * 1e-9),
                  newest.yaw_rate_radps};
  }
  const auto after = std::upper_bound(samples_.begin(), samples_.end(), stamp_ns,
                                      [](int64_t t, const Sample& s) { return t < s.stamp_ns; });
  const auto& b = *after;
  const auto& a = *(after - 1);
  // A gap wider than the allowed age is a dropout, not something to bridge.
  if (b.stamp_ns - a.stamp_ns > 2 * max_age_ns) return std::nullopt;
  const double t = static_cast<double>(stamp_ns - a.stamp_ns) / static_cast<double>(b.stamp_ns - a.stamp_ns);
  return Sample{stamp_ns, wrap(a.yaw_rad + t * wrap(b.yaw_rad - a.yaw_rad)),
                a.yaw_rate_radps + t * (b.yaw_rate_radps - a.yaw_rate_radps)};
}
}  // namespace sentry_link
