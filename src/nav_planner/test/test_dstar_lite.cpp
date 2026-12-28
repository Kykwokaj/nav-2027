#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <random>

#include "nav_planner/dstar_lite.hpp"

using nav_planner::Cell;
using nav_planner::DStarLite;
using nav_planner::GridInfo;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr float kBlocked = std::numeric_limits<float>::infinity();

GridInfo grid(int width, int height, double resolution = 0.05) {
  return {width, height, resolution, Eigen::Vector2d::Zero()};
}

/// The edge rule, written again on purpose: the test must not share the search's own.
double edge(const GridInfo& info, const std::vector<float>& cost, Cell a, Cell b) {
  const double mean = (double(cost[info.index(a)]) + cost[info.index(b)]) / 2;
  if (a.x == b.x || a.y == b.y) return mean * info.resolution;
  if (std::isinf(cost[info.index({a.x, b.y})]) || std::isinf(cost[info.index({b.x, a.y})])) return kInf;
  return mean * info.resolution * std::sqrt(2.0);
}

/// Distance of every cell to the goal.
std::vector<double> dijkstra(const GridInfo& info, const std::vector<float>& cost, Cell goal) {
  std::vector<double> distance(info.size(), kInf);
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  if (std::isinf(cost[info.index(goal)])) return distance;
  distance[info.index(goal)] = 0.0;
  queue.emplace(0.0, info.index(goal));
  while (!queue.empty()) {
    const auto [d, u] = queue.top();
    queue.pop();
    if (d > distance[u]) continue;
    const Cell c = info.cell(u);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const Cell n{c.x + dx, c.y + dy};
        if (n == c || !info.contains(n)) continue;
        const double next = d + edge(info, cost, c, n);
        if (next < distance[info.index(n)]) {
          distance[info.index(n)] = next;
          queue.emplace(next, info.index(n));
        }
      }
    }
  }
  return distance;
}

double pathCost(const GridInfo& info, const std::vector<float>& cost, const std::vector<Cell>& path) {
  double sum = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    if (std::abs(path[i].x - path[i - 1].x) > 1 || std::abs(path[i].y - path[i - 1].y) > 1) return kInf;
    sum += edge(info, cost, path[i - 1], path[i]);
  }
  return sum;
}

}  // namespace

TEST(DStarLite, StraightLine) {
  const GridInfo info = grid(10, 3, 1.0);
  DStarLite search(info);
  search.setGoal({9, 1});
  ASSERT_TRUE(search.plan({0, 1}));
  EXPECT_DOUBLE_EQ(search.distance({0, 1}), 9.0);
  EXPECT_EQ(search.path({0, 1}).size(), 10u);
}

TEST(DStarLite, DoesNotCutCorners) {
  const GridInfo info = grid(2, 2, 1.0);
  DStarLite search(info);
  search.setGoal({1, 1});
  search.setCost(info.index({1, 0}), kBlocked);
  ASSERT_TRUE(search.plan({0, 0}));
  EXPECT_DOUBLE_EQ(search.distance({0, 0}), 2.0);
  search.setCost(info.index({0, 1}), kBlocked);
  EXPECT_FALSE(search.plan({0, 0}));
}

// Obstacles, costs, start and goal all change between plans. An incremental bug shows as a cost
// that differs from a search from scratch, or as a path that does not add up to it.
TEST(DStarLite, MatchesDijkstraWhileTheGridChanges) {
  int reachable = 0, unreachable = 0;
  for (int seed = 0; seed < 60; ++seed) {
    std::mt19937 random(seed);
    const auto pick = [&](int n) { return static_cast<int>(random() % n); };
    const GridInfo info = grid(20 + pick(30), 20 + pick(30));
    const int density = 5 + pick(35);  // percent
    const auto randomCost = [&] {
      return pick(100) < density ? kBlocked : pick(2) ? 1.0f : 1.0f + pick(1000) / 100.0f;
    };
    const auto randomCell = [&] { return Cell{pick(info.width), pick(info.height)}; };

    std::vector<float> cost(info.size(), 1.0f);
    DStarLite search(info);
    Cell goal = randomCell(), start = randomCell();
    search.setGoal(goal);
    for (int round = 0; round < 60; ++round) {
      if (round % 15 == 0) {
        for (int i = 0; i < info.size(); ++i) search.setCost(i, cost[i] = randomCost());
      } else {
        // A block moves in, or cells change one by one.
        const Cell corner = randomCell();
        const float block = pick(2) ? kBlocked : 1.0f;
        for (int k = 0; k < 40; ++k) {
          const Cell c = round % 2 ? Cell{corner.x + k % 8, corner.y + k / 8} : randomCell();
          if (!info.contains(c)) continue;
          search.setCost(info.index(c), cost[info.index(c)] = round % 2 ? block : randomCost());
        }
      }
      if (round % 20 == 19) search.setGoal(goal = randomCell());
      start = {std::clamp(start.x + pick(3) - 1, 0, info.width - 1),
               std::clamp(start.y + pick(3) - 1, 0, info.height - 1)};
      if (pick(10) == 0) start = randomCell();

      const double expected = std::isinf(cost[info.index(start)])
                                  ? kInf
                                  : dijkstra(info, cost, goal)[info.index(start)];
      ASSERT_EQ(search.plan(start), !std::isinf(expected)) << "seed " << seed << " round " << round;
      if (std::isinf(expected)) {
        ++unreachable;
        continue;
      }
      ++reachable;
      ASSERT_NEAR(search.distance(start), expected, 1e-9) << "seed " << seed << " round " << round;
      const auto path = search.path(start);
      ASSERT_FALSE(path.empty());
      ASSERT_TRUE(path.front() == start && path.back() == goal);
      ASSERT_NEAR(pathCost(info, cost, path), expected, 1e-9) << "seed " << seed << " round " << round;
    }
  }
  EXPECT_GT(reachable, 1000);
  EXPECT_GT(unreachable, 300);
}

// An obstacle flickers behind the start, where the search never gets to: the queue must not grow.
TEST(DStarLite, StaysCorrectAfterManyChangesOutOfReach) {
  const GridInfo info = grid(40, 10);
  DStarLite search(info);
  search.setGoal({0, 5});
  for (int round = 0; round < 5001; ++round) {
    for (int y = 0; y < 10; ++y) search.setCost(info.index({30, y}), round % 2 ? kBlocked : 1.0f);
    ASSERT_TRUE(search.plan({10, 5}));
  }
  ASSERT_TRUE(search.plan({39, 5}));
  EXPECT_NEAR(search.distance({39, 5}), 39 * 0.05, 1e-9);
}
