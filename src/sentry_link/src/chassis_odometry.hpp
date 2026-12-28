#pragma once
// Moves the LiDAR IMU's odometry to base_link: the chassis centre, with the gimbal's heading.
//
// Frames, in odom:
//   I  the LiDAR's IMU, as TriLIO reports it
//   G  the gimbal's yaw stage: origin on the yaw axis at ground height, x along the gimbal's heading
//   C  the chassis: origin at its centre at ground height, x forward; R_G = R_C * R_z(yaw)
//   base_link: the origin of C with the axes of G
// Yaw is the encoder's: the gimbal relative to the chassis, counterclockwise positive.
// I is taken as fixed in G: a LiDAR that also pitches with the barrel would need the pitch encoder.

#include <Eigen/Geometry>

#include <cstdint>
#include <deque>
#include <optional>

namespace sentry_link
{
struct Extrinsics
{
  Eigen::Vector3d yaw_axis_in_chassis{Eigen::Vector3d::Zero()};
  Eigen::Vector3d imu_in_gimbal{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d imu_rotation_in_gimbal{Eigen::Matrix3d::Identity()};
};

// The twist is in the body's own axes, at the body's own origin (nav_msgs/Odometry's convention).
struct BodyOdometry
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
};

BodyOdometry baseFromImu(const BodyOdometry& imu, double yaw_rad, double yaw_rate_radps,
                         const Extrinsics& extrinsics);

// Recent yaw encoder samples, read at an odometry stamp.
class YawHistory
{
public:
  struct Sample
  {
    int64_t stamp_ns{};
    double yaw_rad{};
    double yaw_rate_radps{};
  };

  void add(const Sample& sample);
  // Interpolated between the samples around `stamp_ns` (the short way across +-pi). A stamp at most
  // `max_age_ns` past the newest sample is extrapolated at that sample's rate. Empty when the
  // encoder has been silent for longer or the stamp is older than every sample kept.
  std::optional<Sample> at(int64_t stamp_ns, int64_t max_age_ns) const;

private:
  static constexpr int64_t kKeepNs = 1'000'000'000;
  std::deque<Sample> samples_;
};
}  // namespace sentry_link
