#include "chassis_odometry.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace sentry_link;
using Eigen::Vector3d;

namespace
{
Eigen::Matrix3d rx(double angle) { return Eigen::AngleAxisd(angle, Vector3d::UnitX()).toRotationMatrix(); }
Eigen::Matrix3d rz(double angle) { return Eigen::AngleAxisd(angle, Vector3d::UnitZ()).toRotationMatrix(); }

Extrinsics extrinsics()
{
  Extrinsics e;
  e.yaw_axis_in_chassis = {0.10, -0.05, 0.0};
  e.imu_in_gimbal = {0.12, 0.03, 0.45};
  e.imu_rotation_in_gimbal = rx(M_PI) * rz(-0.4);  // upside down, and turned
  return e;
}

// A chassis that drives a circle and spins, on a floor that tilts, while the gimbal turns on it.
struct Pose
{
  Vector3d chassis;
  Eigen::Matrix3d r_chassis;
  double yaw;
};

Pose poseAt(double t)
{
  return {{2.0 * std::cos(0.7 * t), 1.5 * std::sin(0.7 * t), 0.1 * t}, rx(0.05 * std::sin(t)) * rz(0.4 + 6.0 * t),
          1.2 - 4.0 * t + 0.3 * std::sin(2.0 * t)};
}

double yawRateAt(double t) { return -4.0 + 0.6 * std::cos(2.0 * t); }

Eigen::Matrix3d imuRotationAt(double t, const Extrinsics& e)
{
  const auto p = poseAt(t);
  return p.r_chassis * rz(p.yaw) * e.imu_rotation_in_gimbal;
}

Vector3d imuPositionAt(double t, const Extrinsics& e)
{
  const auto p = poseAt(t);
  return p.chassis + p.r_chassis * (e.yaw_axis_in_chassis + rz(p.yaw) * e.imu_in_gimbal);
}

constexpr double kStep = 1e-5;

// The rotation vector per second from `a` to `b`, a central difference's ends, in the middle's axes.
Vector3d bodyRate(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
{
  const Eigen::AngleAxisd turn(a.transpose() * b);
  return turn.axis() * turn.angle() / (2.0 * kStep);
}

void expectNear(const Vector3d& actual, const Vector3d& expected, double tolerance)
{
  EXPECT_LT((actual - expected).norm(), tolerance) << actual.transpose() << " vs " << expected.transpose();
}
}  // namespace

// Poses alone define the expected twists, by differentiation, so the test shares no velocity formula
// with the code.
TEST(ChassisOdometry, MatchesTheDerivativeOfASyntheticMotion)
{
  const auto e = extrinsics();
  const auto baseRotation = [](double at) -> Eigen::Matrix3d { return poseAt(at).r_chassis * rz(poseAt(at).yaw); };
  for (double t = 0.0; t < 3.0; t += 0.37) {
    // TriLIO's convention: the twist in the IMU's own axes, at its origin.
    const Eigen::Matrix3d r_imu = imuRotationAt(t, e);
    BodyOdometry imu;
    imu.position = imuPositionAt(t, e);
    imu.orientation = Eigen::Quaterniond(r_imu);
    imu.linear = r_imu.transpose() * (imuPositionAt(t + kStep, e) - imuPositionAt(t - kStep, e)) / (2.0 * kStep);
    imu.angular = bodyRate(imuRotationAt(t - kStep, e), imuRotationAt(t + kStep, e));

    const auto base = baseFromImu(imu, poseAt(t).yaw, yawRateAt(t), e);

    const Eigen::Matrix3d r_base = baseRotation(t);
    expectNear(base.position, poseAt(t).chassis, 1e-9);
    EXPECT_LT((base.orientation.toRotationMatrix() - r_base).norm(), 1e-9);
    expectNear(base.linear,
               r_base.transpose() * (poseAt(t + kStep).chassis - poseAt(t - kStep).chassis) / (2.0 * kStep), 1e-6);
    expectNear(base.angular, bodyRate(baseRotation(t - kStep), baseRotation(t + kStep)), 1e-6);
  }
}

// Worked by hand: the IMU hangs upside down 0.2 m ahead of the yaw axis, the gimbal turns left at
// 3 rad/s on a still chassis. The IMU moves left at 0.6 m/s, which is its own -y, about its own -z.
TEST(ChassisOdometry, AStillChassisStaysPutUnderATurningGimbalWithAnUpsideDownImu)
{
  Extrinsics e;
  e.imu_in_gimbal = {0.2, 0.0, 0.5};
  e.imu_rotation_in_gimbal = rx(M_PI);
  BodyOdometry imu;
  imu.position = {0.2, 0.0, 0.5};
  imu.orientation = Eigen::Quaterniond(rx(M_PI));
  imu.linear = {0.0, -0.6, 0.0};
  imu.angular = {0.0, 0.0, -3.0};
  const auto base = baseFromImu(imu, 0.0, 3.0, e);
  expectNear(base.position, Vector3d::Zero(), 1e-9);
  expectNear(base.linear, Vector3d::Zero(), 1e-9);
  expectNear(base.angular, {0.0, 0.0, 3.0}, 1e-9);
  EXPECT_LT((base.orientation.toRotationMatrix() - Eigen::Matrix3d::Identity()).norm(), 1e-9);
}

TEST(ChassisOdometry, YawInterpolatesTheShortWayAcrossPi)
{
  YawHistory history;
  history.add({1'000'000, M_PI - 0.1, 1.0});
  history.add({3'000'000, -M_PI + 0.1, 3.0});
  const auto middle = history.at(2'000'000, 20'000'000);
  ASSERT_TRUE(middle.has_value());
  EXPECT_NEAR(std::fabs(middle->yaw_rad), M_PI, 1e-9);
  EXPECT_NEAR(middle->yaw_rate_radps, 2.0, 1e-9);
  EXPECT_NEAR(history.at(1'500'000, 20'000'000)->yaw_rad, M_PI - 0.05, 1e-9);
}

TEST(ChassisOdometry, AStaleOrMissingYawGivesNothing)
{
  YawHistory history;
  EXPECT_FALSE(history.at(0, 20'000'000).has_value());
  history.add({100'000'000, 0.5, -5.0});
  EXPECT_FALSE(history.at(99'000'000, 20'000'000).has_value()) << "older than every sample";
  ASSERT_TRUE(history.at(110'000'000, 20'000'000).has_value());
  EXPECT_NEAR(history.at(110'000'000, 20'000'000)->yaw_rad, 0.45, 1e-9) << "extrapolated by 10 ms";
  EXPECT_FALSE(history.at(121'000'000, 20'000'000).has_value()) << "encoder silent too long";
  history.add({200'000'000, 0.6, 0.0});
  EXPECT_FALSE(history.at(150'000'000, 20'000'000).has_value()) << "a dropout is not bridged";
}

TEST(ChassisOdometry, ClockJitterDropsASampleButKeepsTheHistory)
{
  constexpr int64_t t0 = 5'000'000'000;
  YawHistory history;
  history.add({t0 + 100'000'000, 0.10, 0.0});
  history.add({t0 + 104'500'000, 0.20, 0.0});
  // 2 ms back: jitter in the clock estimate, not a restart.
  history.add({t0 + 102'500'000, 9.0, 0.0});
  const auto between = history.at(t0 + 102'250'000, 20'000'000);
  ASSERT_TRUE(between.has_value()) << "history was cleared by a small step back";
  EXPECT_NEAR(between->yaw_rad, 0.15, 1e-9);

  // Seconds back: the source restarted, so the old history goes.
  history.add({1'000'000, -0.5, 0.0});
  EXPECT_FALSE(history.at(t0 + 102'250'000, 20'000'000).has_value());
  EXPECT_DOUBLE_EQ(history.at(1'000'000, 20'000'000)->yaw_rad, -0.5);
}
