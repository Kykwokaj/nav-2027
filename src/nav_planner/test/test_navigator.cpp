#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <random>

#include "nav_planner/navigator.hpp"

using namespace nav_planner;
using Eigen::Vector2d;

namespace {

constexpr double kResolution = 0.05;
constexpr double kPeriod = 0.05;

Params params() {
  Params p;
  p.velocity = {0.8, 0.5, 0.2};
  return p;
}

/// A room with walls all round, and boxes given by two corners in metres.
struct Room {
  GridInfo info;
  std::vector<int8_t> cells;

  Room(double width, double height)
      : info{int(std::lround(width / kResolution)), int(std::lround(height / kResolution)), kResolution, {0, 0}},
        cells(info.size(), 0) {
    box({0, 0}, {width, kResolution});
    box({0, height - kResolution}, {width, height});
    box({0, 0}, {kResolution, height});
    box({width - kResolution, 0}, {width, height});
  }
  void box(Vector2d low, Vector2d high) {
    for (int i = 0; i < info.size(); ++i) {
      const Vector2d p = info.center(info.cell(i));
      if ((p.array() > low.array()).all() && (p.array() < high.array()).all()) cells[i] = 100;
    }
  }
  /// Clearance of a point from the true shapes, to the nearest cell centre.
  double clearance(Vector2d p) const {
    double best = 1e9;
    for (int i = 0; i < info.size(); ++i) {
      if (cells[i]) best = std::min(best, (info.center(info.cell(i)) - p).norm());
    }
    return best;
  }
};

/// What the live map gives: a 0.05 m field around `at`, in an odom frame equal to the map's.
DistanceField liveField(Vector2d at, const std::vector<Vector2d>& obstacles) {
  DistanceField f;
  f.info = {240, 240, 0.05, at - Vector2d(6, 6)};
  for (int i = 0; i < f.info.size(); ++i) {
    double best = 6.0;
    for (const auto& o : obstacles) {
      const Vector2d cell = f.info.center(f.info.cellAt(o));
      best = std::min(best, (f.info.center(f.info.cell(i)) - cell).norm() - 0.025);
    }
    f.distance.push_back(std::max(0.0, best));
  }
  return f;
}

/// A chassis that follows the command after a delay, with a lag and an acceleration limit.
struct Chassis {
  Vector2d position;
  Vector2d velocity = Vector2d::Zero();
  double lag = 0.1;
  double max_acceleration = 4.0;
  std::deque<Vector2d> pending{2, Vector2d::Zero()};  // 0.1 s

  void drive(const Vector2d& command) {
    pending.push_back(command);
    const Vector2d target = pending.front();
    pending.pop_front();
    constexpr int kSteps = 10;
    const double dt = kPeriod / kSteps;
    for (int i = 0; i < kSteps; ++i) {
      Vector2d a = (target - velocity) / lag;
      if (a.norm() > max_acceleration) a *= max_acceleration / a.norm();
      velocity += a * dt;
      position += velocity * dt;
    }
  }
};

const Eigen::Isometry2d kSame = Eigen::Isometry2d::Identity();

}  // namespace

TEST(DistanceField, MatchesBruteForce) {
  std::mt19937 random(1);
  for (int round = 0; round < 20; ++round) {
    const GridInfo info{5 + int(random() % 30), 5 + int(random() % 30), 0.1, {0, 0}};
    std::vector<int8_t> cells(info.size(), 0);
    for (int k = 0; k < round; ++k) cells[random() % cells.size()] = 100;
    const auto field = distanceField(info, cells);
    for (int i = 0; i < info.size(); ++i) {
      double best = 1e9;
      for (int j = 0; j < info.size(); ++j) {
        if (cells[j]) best = std::min(best, (info.center(info.cell(i)) - info.center(info.cell(j))).norm());
      }
      if (round == 0) {
        ASSERT_TRUE(std::isinf(field.distance[i]));
      } else {
        ASSERT_NEAR(field.distance[i], std::max(0.0, best - 0.05), 1e-5);
      }
    }
  }
}

TEST(Navigator, IdleWithoutMapOrGoal) {
  Navigator navigator(params());
  EXPECT_EQ(navigator.step({1, 1}, {0, 0}, 0).status, Status::kIdle);
  const Room room(4, 4);
  navigator.setMap(room.info, room.cells);
  const auto step = navigator.step({1, 1}, {0, 0}, 0);
  EXPECT_EQ(step.status, Status::kIdle);
  EXPECT_EQ(step.velocity, Vector2d::Zero());
}

TEST(Navigator, GoalMayComeBeforeTheMap) {
  Navigator navigator(params());
  navigator.setGoal({3, 1});
  const Room room(4, 4);
  navigator.setMap(room.info, room.cells);
  EXPECT_EQ(navigator.step({1, 1}, {0, 0}, 0).status, Status::kDriving);
}

// Drives round a wall with a delayed, lagging chassis. The path and the robot both stay out of the
// robot's radius, the speed stays within the limit, and the robot does not swing past the goal.
TEST(Navigator, DrivesRoundAWallToTheGoal) {
  Room room(8, 6);
  room.box({4, 0}, {4.2, 4});
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  const Vector2d goal(6.5, 1.5);
  navigator.setGoal(goal);
  Chassis chassis{{1.5, 1.5}};
  double top_speed = 0, time = 0, closest = 1e9;
  Navigator::Step step;
  for (; time < 20; time += kPeriod) {
    step = navigator.step(chassis.position, chassis.velocity, time);
    if (step.status != Status::kDriving) break;
    for (const auto& p : step.path) ASSERT_GE(room.clearance(p), 0.35 - kResolution);
    ASSERT_LE(step.velocity.norm(), 1.5 + 1e-9);
    chassis.drive(step.velocity);
    top_speed = std::max(top_speed, chassis.velocity.norm());
    closest = std::min(closest, room.clearance(chassis.position));
  }
  EXPECT_EQ(step.status, Status::kArrived);
  for (int i = 0; i < 20; ++i) chassis.drive(navigator.step(chassis.position, chassis.velocity, time += kPeriod).velocity);
  EXPECT_LT((chassis.position - goal).norm(), 0.1);
  EXPECT_LT(chassis.velocity.norm(), 1e-3);
  EXPECT_GT(top_speed, 1.3);
  EXPECT_GE(closest, 0.35);
  std::printf("reached the goal in %.1f s, top speed %.2f m/s, closest %.2f m to a wall\n", time, top_speed, closest);
}

// Last season's cost rule let a path cross live obstacles. This one closes the only gap.
TEST(Navigator, LiveObstacleIsForbiddenNotExpensive) {
  Room room(8, 4);
  room.box({4, 0}, {4.2, 1.5});
  room.box({4, 2.7}, {4.2, 4});
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({6.5, 2});
  const Vector2d at(1.5, 2);
  EXPECT_EQ(navigator.step(at, {0, 0}, 0).status, Status::kDriving);

  navigator.setLive(liveField(at, {{4.1, 2.1}}), kSame);
  const auto blocked = navigator.step(at, {0, 0}, 1);
  EXPECT_EQ(blocked.status, Status::kUnreachable);
  EXPECT_EQ(blocked.velocity, Vector2d::Zero());

  // It goes away, and the robot goes on at once.
  navigator.setLive(liveField(at, {}), kSame);
  EXPECT_EQ(navigator.step(at, {0, 0}, 2).status, Status::kDriving);
}

TEST(Navigator, GoesRoundALiveObstacle) {
  const Room room(8, 6);
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({6.5, 3});
  const Vector2d at(1.5, 3), obstacle(4, 3);
  navigator.setLive(liveField(at, {obstacle}), kSame);
  const auto step = navigator.step(at, {0, 0}, 0);
  ASSERT_EQ(step.status, Status::kDriving);
  for (const auto& p : step.path) EXPECT_GE((p - obstacle).norm(), 0.35);
}

TEST(Navigator, LiveFieldIsTurnedIntoTheMap) {
  const Room room(8, 8);
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  Eigen::Isometry2d map_from_odom = Eigen::Isometry2d::Identity();
  map_from_odom.translate(Vector2d(3, 4));
  map_from_odom.rotate(0.7);
  const Vector2d obstacle(1.2, 0.8);  // odom
  navigator.setLive(liveField({0, 0}, {obstacle}), map_from_odom.inverse());
  const auto clearance = [&](Vector2d p) { return navigator.clearance(room.info.index(room.info.cellAt(p))); };
  const Vector2d in_map = map_from_odom * obstacle;
  EXPECT_LT(clearance(in_map), 0.06);
  EXPECT_NEAR(clearance(in_map + Vector2d(1, 0)), 0.95, 0.12);
  EXPECT_NEAR(clearance(in_map + Vector2d(0, -1)), 0.95, 0.12);
}

TEST(Navigator, UnreachableGoalStops) {
  Room room(8, 6);
  room.box({4, 0}, {4.2, 6});
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({6, 3});
  for (int i = 0; i < 3; ++i) {
    const auto step = navigator.step({2, 3}, {0.5, 0}, i * kPeriod);
    EXPECT_EQ(step.status, Status::kUnreachable);
    EXPECT_EQ(step.velocity, Vector2d::Zero());
    EXPECT_TRUE(step.path.empty());
  }
  navigator.setGoal({4.3, 3});  // beside the wall
  EXPECT_EQ(navigator.step({2, 3}, {0, 0}, 1).status, Status::kGoalBlocked);
  navigator.setGoal({40, 3});
  EXPECT_EQ(navigator.step({2, 3}, {0, 0}, 1).status, Status::kGoalBlocked);
  navigator.setGoal({2.5, 3});
  EXPECT_EQ(navigator.step({-1, 3}, {0, 0}, 1).status, Status::kOffMap);
}

TEST(Navigator, ParametersChangeWhileDriving) {
  Room room(8, 6);
  room.box({4, 0}, {4.2, 2.5});
  room.box({4, 3.5}, {4.2, 6});
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({6.5, 3});
  Chassis chassis{{1, 3}};
  double time = 0;
  const auto drive = [&](double seconds) {
    double fastest = 0;
    for (const double end = time + seconds; time < end; time += kPeriod) {
      const auto step = navigator.step(chassis.position, chassis.velocity, time);
      chassis.drive(step.velocity);
      fastest = std::max(fastest, step.velocity.norm());
    }
    return fastest;
  };
  EXPECT_GT(drive(1.0), 1.0);

  Params p = params();
  p.max_speed = 0.4;
  navigator.setParams(p);
  drive(0.5);
  EXPECT_LE(drive(0.5), 0.4 + 1e-9);

  p.robot_radius = 0.6;  // too wide for the gap
  navigator.setParams(p);
  EXPECT_EQ(navigator.step({1, 3}, {0, 0}, time += kPeriod).status, Status::kUnreachable);
  p.robot_radius = 0.35;
  navigator.setParams(p);
  EXPECT_EQ(navigator.step({1, 3}, {0, 0}, time += kPeriod).status, Status::kDriving);

  p.max_speed = -1;  // refused, so 0.4 stays
  EXPECT_THROW(navigator.setParams(p), std::invalid_argument);
  EXPECT_LE(drive(1.0), 0.4 + 1e-9);
}

// The goal is 0.05 m too close to a wall. The robot stops at the nearest allowed place.
TEST(Navigator, GoalJustInsideInflation) {
  const Room room(6, 6);
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  const Vector2d goal(0.35, 3);
  navigator.setGoal(goal);
  Chassis chassis{{3, 3}};
  Navigator::Step step;
  for (double time = 0; time < 10; time += kPeriod) {
    step = navigator.step(chassis.position, chassis.velocity, time);
    if (step.status != Status::kDriving) break;
    EXPECT_GE(room.clearance(step.path.back()), 0.35);
    chassis.drive(step.velocity);
  }
  EXPECT_EQ(step.status, Status::kArrived) << describe(step.status);
}

// The tolerance is a circle of the configured size, and arrival holds until the next goal.
TEST(Navigator, ArrivalToleranceIsACircle) {
  const Room room(6, 6);
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({3, 3});
  EXPECT_EQ(navigator.step({3.08, 3.08}, {0, 0}, 0).status, Status::kDriving);  // inside a square, not the circle
  EXPECT_EQ(navigator.step({3.08, 3.04}, {0, 0}, 1).status, Status::kArrived);
  EXPECT_EQ(navigator.step({3.5, 3.5}, {0, 0}, 2).status, Status::kArrived);
  navigator.setGoal({3, 3});
  EXPECT_EQ(navigator.step({3.5, 3.5}, {0, 0}, 3).status, Status::kDriving);
}

// The robot stands within its radius of a wall, then of a live obstacle, and gets out without ever
// getting closer.
TEST(Navigator, FindsTheWayOutOfInflation) {
  const Room room(6, 6);
  for (const bool live : {false, true}) {
    Navigator navigator(params());
    navigator.setMap(room.info, room.cells);
    navigator.setGoal({4, 3});
    const Vector2d obstacle = live ? Vector2d(2.25, 3) : Vector2d(0.025, 3);
    Chassis chassis{obstacle + Vector2d(-0.2 + (live ? 0 : 0.4), 0.02)};
    double closest = (chassis.position - obstacle).norm();
    const double at_first = closest;
    double time = 0;
    Navigator::Step step;
    for (; time < 15; time += kPeriod) {
      if (live) navigator.setLive(liveField(chassis.position, {obstacle}), kSame);
      step = navigator.step(chassis.position, chassis.velocity, time);
      if (step.status != Status::kDriving) break;
      chassis.drive(step.velocity);
      closest = std::min(closest, live ? (chassis.position - obstacle).norm() : room.clearance(chassis.position));
    }
    EXPECT_EQ(step.status, Status::kArrived) << describe(step.status);
    EXPECT_GE(closest, at_first - 0.05);
  }
}

TEST(Navigator, NoWayOutMeansStop) {
  Room room(6, 6);
  room.box({2, 2}, {2.6, 2.05});
  room.box({2, 2.55}, {2.6, 2.6});
  room.box({2, 2}, {2.05, 2.6});
  room.box({2.55, 2}, {2.6, 2.6});
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({5, 5});
  const auto step = navigator.step({2.3, 2.3}, {0, 0}, 0);
  EXPECT_EQ(step.status, Status::kBoxedIn);
  EXPECT_EQ(step.velocity, Vector2d::Zero());
}

// Whatever the controller asks for, a robot that brakes as configured must be able to stop. Random
// positions, speeds and obstacles near the path.
TEST(Navigator, NeverCommandsASpeedItCannotStopFrom) {
  Room room(8, 8);
  room.box({3, 3}, {3.5, 5});
  room.box({5, 1}, {5.2, 6});
  const Params p = params();
  std::mt19937 random(3);
  std::uniform_real_distribution<double> anywhere(0.5, 7.5), speed(-1.5, 1.5);
  int driving = 0, limited = 0;
  Navigator navigator(p);
  navigator.setMap(room.info, room.cells);
  for (int round = 0; round < 400; ++round) {
    const Vector2d at(anywhere(random), anywhere(random)), obstacle(anywhere(random), anywhere(random));
    navigator.setLive(liveField(at, {obstacle}), kSame);
    navigator.setGoal({anywhere(random), anywhere(random)});
    Vector2d measured(speed(random), speed(random));
    if (room.clearance(at) < 0.45 || (at - obstacle).norm() < 0.55) continue;
    for (int i = 0; i < 5; ++i) {
      const auto step = navigator.step(at, measured, round + i * kPeriod);
      if (step.status != Status::kDriving) break;
      const double v = step.velocity.norm();
      if (v < 1e-6) continue;
      ++driving;
      if (v < 0.5) ++limited;
      const double distance = v * p.latency + v * v / (2 * p.braking_deceleration);
      const Vector2d end = at + step.velocity / v * distance;
      for (double s = 0; s <= 1; s += 0.1) {
        const Vector2d q = at + s * (end - at);
        ASSERT_GE(room.clearance(q), p.robot_radius - 1e-9) << "v " << v;
        ASSERT_GE((q - obstacle).norm(), p.robot_radius - 0.05) << "v " << v;  // the live cell is 0.05 m
      }
    }
  }
  EXPECT_GT(driving, 500);
  EXPECT_GT(limited, 10);
}

// A wall appears across the path at full speed, as late as the parameters allow for.
TEST(Navigator, StopsForAnObstacleThatAppears) {
  const Room room(10, 3);
  Navigator navigator(params());
  navigator.setMap(room.info, room.cells);
  navigator.setGoal({9, 1.5});
  Chassis chassis{{1, 1.5}};
  double time = 0;
  while (chassis.position.x() < 4) {
    ASSERT_LT(time, 10);
    chassis.drive(navigator.step(chassis.position, chassis.velocity, time += kPeriod).velocity);
  }
  const double braking = 1.5 * 0.2 + 1.5 * 1.5 / (2 * 2.0);
  const double wall = chassis.position.x() + 0.35 + 0.15 + braking;
  std::vector<Vector2d> points;
  for (double y = 0; y < 3; y += 0.1) points.push_back({wall, y});
  for (int i = 0; i < 40; ++i) {
    navigator.setLive(liveField(chassis.position, points), kSame);
    chassis.drive(navigator.step(chassis.position, chassis.velocity, time += kPeriod).velocity);
  }
  EXPECT_LT(chassis.velocity.norm(), 1e-3);
  EXPECT_GE(wall - chassis.position.x(), 0.35);
}

// The robot's odometry repeats when it is slower than the controller. The last output holds.
TEST(VelocityPid, HoldsWithoutANewMeasurement) {
  VelocityPid pid({0.8, 0.5, 0.2}, 1.5, 5.0);
  pid.update({1, 0}, {0, 0}, 0.0);
  const Vector2d first = pid.update({1, 0}, {0, 0}, 0.1);
  EXPECT_EQ(pid.update({1, 0}, {0, 0}, 0.1), first);
  EXPECT_NEAR(first.x(), 0.5, 1e-9);  // 5 m/s^2 for 0.1 s, from rest
}

// The worst case of planning at the speed of the control loop, on the map size of an RMUL field.
TEST(Navigator, PlanningTime) {
  using Clock = std::chrono::steady_clock;
  const auto ms = [](Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); };
  Room room(30, 17);
  for (int i = 0; i < 6; ++i) {
    const double x = 4 + 4 * i;
    room.box({x, i % 2 ? 0.0 : 3.0}, {x + 0.3, i % 2 ? 14.0 : 17.0});
  }
  Navigator navigator(params());
  auto start = Clock::now();
  navigator.setMap(room.info, room.cells);
  std::printf("map of %d cells: %.1f ms\n", room.info.size(), ms(Clock::now() - start));

  const Vector2d goal(28.5, 15.5);
  navigator.setGoal(goal);
  Chassis chassis{{1.5, 15.5}};
  start = Clock::now();
  ASSERT_EQ(navigator.step(chassis.position, chassis.velocity, 0).status, Status::kDriving);
  std::printf("first plan: %.1f ms\n", ms(Clock::now() - start));

  // The only way out closes and opens again, so the search has to visit everything behind it.
  std::vector<Vector2d> gap;
  for (double y = 0; y < 3.1; y += 0.1) gap.push_back({4.15, y});
  for (const bool closed : {true, false}) {
    const DistanceField field = liveField({3, 3}, closed ? gap : std::vector<Vector2d>{});
    start = Clock::now();
    navigator.setLive(field, kSame);
    EXPECT_EQ(navigator.step(chassis.position, chassis.velocity, 0).status,
              closed ? Status::kUnreachable : Status::kDriving);
    std::printf("the only gap %s: %.1f ms\n", closed ? "closes" : "opens", ms(Clock::now() - start));
  }

  // Drive the whole way with a crowd of obstacles that moves on every step.
  std::mt19937 random(5);
  std::vector<Vector2d> crowd;
  for (int i = 0; i < 10; ++i) crowd.push_back({double(random() % 300) / 10, double(random() % 170) / 10});
  std::vector<double> times;
  double time = 0;
  Navigator::Step step;
  for (; time < 200; time += kPeriod) {
    for (size_t i = 0; i < crowd.size(); ++i) {
      crowd[i].y() += (i % 2 ? 1 : -1) * 1.0 * kPeriod;
      if (crowd[i].y() < 0) crowd[i].y() += 17;
      if (crowd[i].y() > 17) crowd[i].y() -= 17;
    }
    const DistanceField field = liveField(chassis.position, crowd);
    start = Clock::now();
    navigator.setLive(field, kSame);
    step = navigator.step(chassis.position, chassis.velocity, time);
    times.push_back(ms(Clock::now() - start));
    if (step.status == Status::kArrived) break;
    chassis.drive(step.velocity);
  }
  EXPECT_EQ(step.status, Status::kArrived) << describe(step.status);
  std::sort(times.begin(), times.end());
  std::printf("control step with 10 moving obstacles, %zu steps over %.0f s: median %.2f ms, 99%% %.2f ms, worst %.2f ms\n",
              times.size(), time, times[times.size() / 2], times[times.size() * 99 / 100], times.back());
}
