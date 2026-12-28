#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>

#include "nav_planner/live_map.hpp"
#include "nav_planner/navigator.hpp"

using nav_planner::LiveMap;
using rog_map::PointCloud;

namespace {

void add(PointCloud& cloud, double x, double y, double z) {
  pcl::PointXYZI p;
  p.x = x;
  p.y = y;
  p.z = z;
  cloud.push_back(p);
}

/// Floor around `base` with its height as a function of x, except under the box.
template <typename Height>
void addFloor(PointCloud& cloud, const Eigen::Vector3d& base, Height height) {
  for (double x = -5; x <= 5; x += 0.08) {
    for (double y = -5; y <= 5; y += 0.08) add(cloud, base.x() + x, base.y() + y, height(base.x() + x));
  }
}

/// The side of an upright box that faces the robot.
void addFace(PointCloud& cloud, double x, double y, double low, double high) {
  for (double dy = -0.25; dy <= 0.25; dy += 0.03) {
    for (double z = low; z <= high; z += 0.03) add(cloud, x, y + dy, z);
  }
}

}  // namespace

// ROG-Map allows one instance in a process, so all scenes share it. Each is far from the last.
class LiveMapTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { map_ = std::make_unique<LiveMap>(LiveMap::Params{}); }
  static void TearDownTestSuite() { map_.reset(); }

  static void show(const PointCloud& cloud, const Eigen::Vector3d& base) {
    // After a jump the map moves with the first cloud and takes in the next one.
    map_->update(cloud, base);
    for (int i = 0; i < 10; ++i) ASSERT_TRUE(map_->update(cloud, base));
  }
  static float distance(double x, double y) {
    const auto& f = map_->field();
    const auto c = f.info.cellAt({x, y});
    EXPECT_TRUE(f.info.contains(c));
    return f.distance[f.info.index(c)];
  }

  static std::unique_ptr<LiveMap> map_;
};
std::unique_ptr<LiveMap> LiveMapTest::map_;

// odom starts at the LiDAR, so the floor is at -0.5 there. The floor also moves as the robot does.
TEST_F(LiveMapTest, HeightsAreAboveTheGroundUnderTheRobot) {
  double x = 0;
  for (const double ground : {-0.5, 0.0, 1.3}) {
    x += 40;
    const Eigen::Vector3d base(x, 0, ground);
    PointCloud cloud;
    addFloor(cloud, base, [&](double) { return ground + 0.03; });
    addFace(cloud, x + 2, 0, ground + 0.05, ground + 0.4);
    addFace(cloud, x - 2, 0, ground + 1.0, ground + 1.4);  // the robot passes under it
    addFace(cloud, x, 2, ground + 0.02, ground + 0.07);    // and over it
    show(cloud, base);
    EXPECT_LT(distance(x + 2, 0), 0.06) << "ground " << ground;
    EXPECT_GT(distance(x - 2, 0), 1.0) << "ground " << ground;
    EXPECT_GT(distance(x, 2), 1.0) << "ground " << ground;
    EXPECT_GT(distance(x, -3), 1.0) << "ground " << ground;
    EXPECT_NEAR(distance(x + 1, 0), 0.95, 0.1) << "ground " << ground;
  }
}

TEST_F(LiveMapTest, AFrameWithoutUsablePointsIsNotFresh) {
  const Eigen::Vector3d base(200, 0, -0.5);
  EXPECT_FALSE(map_->update(PointCloud(), base));
  PointCloud cloud;
  add(cloud, 200.1, 0.1, -0.2);  // the robot itself
  add(cloud, NAN, 0, 0);
  EXPECT_FALSE(map_->update(cloud, base));
}

TEST_F(LiveMapTest, AnObstacleThatLeavesIsCleared) {
  const Eigen::Vector3d base(300, 0, -0.5);
  PointCloud empty, with_box;
  addFloor(empty, base, [](double) { return -0.5; });
  for (double y = -2; y <= 2; y += 0.05) {
    for (double z = -0.45; z <= 0.5; z += 0.05) add(empty, 304, y, z);  // a wall behind it
  }
  with_box = empty;
  addFace(with_box, 302, 0, -0.45, 0);
  show(with_box, base);
  ASSERT_LT(distance(302, 0), 0.06);
  int frames = 0;
  while (distance(302, 0) < 0.5 && ++frames < 100) ASSERT_TRUE(map_->update(empty, base));
  std::printf("cleared after %d frames\n", frames);
  EXPECT_LE(frames, 20);
}

// A ramp of 12 degrees that starts 1 m ahead, with a box on it.
TEST_F(LiveMapTest, ARampIsGroundAndABoxOnItIsNot) {
  const Eigen::Vector3d base(400, 0, -0.5);
  const auto ramp = [](double x) { return -0.5 + std::max(0.0, x - 401) * std::tan(12 * M_PI / 180); };
  PointCloud cloud;
  addFloor(cloud, base, ramp);
  addFace(cloud, 403, 1.5, ramp(403), ramp(403) + 0.35);
  show(cloud, base);
  EXPECT_LT(distance(403, 1.5), 0.06);
  EXPECT_GT(distance(403, -1), 1.0);
  EXPECT_GT(distance(402, 0), 1.0);
}

// The robot fits through a 1.0 m gap however the wall lies on the live map's cells, with 1 cm of
// noise in the pose that registers each cloud.
TEST_F(LiveMapTest, AOneMetreGapStaysOpen) {
  constexpr double kCell = 0.05;
  const nav_planner::GridInfo info{160, 120, kCell, {0, 0}};
  std::vector<int8_t> walls(info.size(), 0);
  for (int i = 0; i < info.size(); ++i) {
    const Eigen::Vector2d p = info.center(info.cell(i));
    if (std::abs(p.x() - 4) < 0.1 && std::abs(p.y() - 3) > 0.5) walls[i] = 100;
  }
  std::mt19937 random(1);
  std::normal_distribution<double> noise(0, 0.01);
  double far = 1000;
  float least = 1e9f;
  for (const double yaw : {0.0, 0.4, M_PI / 4, 1.2, 2.0, 2.785}) {
    for (const double shift : {0.0, 0.02, 0.04, 0.06, 0.08}) {
      far += 40;
      Eigen::Isometry2d odom_from_map = Eigen::Isometry2d::Identity();
      odom_from_map.translate(Eigen::Vector2d(far + shift, shift));
      odom_from_map.rotate(yaw);
      const Eigen::Vector2d at(2.5, 3);
      const Eigen::Vector2d base = odom_from_map * at;
      for (int frame = 0; frame < 40; ++frame) {
        const Eigen::Vector2d error(noise(random), noise(random));
        PointCloud cloud;
        const auto see = [&](double x, double y) {
          const Eigen::Vector2d p = odom_from_map * Eigen::Vector2d(x, y) + error;
          for (double z = -0.35; z < 0.2; z += 0.05) add(cloud, p.x(), p.y(), z);
        };
        for (const double side : {-1.0, 1.0}) {
          for (double d = 0.5; d < 2.5; d += 0.02) see(3.9, 3 + side * d);         // the front
          for (double x = 3.9; x <= 4.1; x += 0.02) see(x, 3 + side * 0.5);  // and the gap's sides
        }
        map_->update(cloud, {base.x(), base.y(), -0.5});
      }
      nav_planner::Navigator navigator({});
      navigator.setMap(info, walls);
      navigator.setLive(map_->field(), odom_from_map);
      navigator.setGoal({6, 3});
      EXPECT_EQ(navigator.step(at, {0, 0}, 0).status, nav_planner::Status::kDriving)
          << "yaw " << yaw << ", shift " << shift;
      float widest = 0;
      for (double y = 2.5; y < 3.5; y += kCell) {
        widest = std::max(widest, navigator.clearance(info.index(info.cellAt({4.01, y + 0.01}))));
      }
      least = std::min(least, widest);
    }
  }
  std::printf("least clearance in the middle of a 1.0 m gap: %.3f m\n", least);
}

// A person who walks behind the robot leaves marks that no ray reaches again. A wall in view stays.
TEST_F(LiveMapTest, ForgetsWhatNoReturnConfirms) {
  const Eigen::Vector3d base(700, 0, -0.5);
  PointCloud wall, both;
  addFace(wall, base.x() + 2, 0, -0.4, 0.2);
  both = wall;
  addFace(both, base.x() - 2, 0, -0.4, 0.2);
  double now = 1e6;  // s
  for (int i = 0; i < 5; ++i) map_->update(both, base, now);
  const auto show_wall = [&](double seconds) {
    for (const double end = now + seconds; now < end; now += 0.05) map_->update(wall, base, now);
  };
  show_wall(4.5);
  EXPECT_LT(distance(base.x() - 2, 0), 0.1F);
  show_wall(1.0);
  EXPECT_GT(distance(base.x() - 2, 0), 1.0F);
  EXPECT_LT(distance(base.x() + 2, 0), 0.1F);
}

// A wall close by takes most of the points. Late steps also carry several clouds at once, and must
// not take so long that the next one is later still.
TEST_F(LiveMapTest, UpdateTime) {
  double x = 500;
  for (const double wall : {4.0, 1.0}) {
    for (const int count : {10000, 40000}) {
      x += 40;
      const Eigen::Vector3d base(x, 0, -0.5);
      PointCloud cloud;
      for (int i = 0; i < count; ++i) {  // 10000 points are one control step of a MID360
        const double angle = i * 2.399963, down = -0.13 + 1.0 * i / count;
        double range = wall / std::cos(down);
        if (down > 0) range = std::min(range, 0.5 / std::sin(down));
        add(cloud, x + range * std::cos(down) * std::cos(angle), range * std::cos(down) * std::sin(angle),
            -range * std::sin(down));
      }
      map_->update(cloud, base);
      std::vector<double> times;
      for (int i = 0; i < 50; ++i) {
        const auto start = std::chrono::steady_clock::now();
        ASSERT_TRUE(map_->update(cloud, base));
        times.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
      }
      std::sort(times.begin(), times.end());
      std::printf("live map update, wall at %.0f m, %d points: median %.1f ms, worst %.1f ms\n", wall, count,
                  times[25], times.back());
    }
  }
}
