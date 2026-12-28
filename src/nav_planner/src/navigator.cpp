#include "nav_planner/navigator.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include <utility>

namespace nav_planner {
namespace {

constexpr float kForbidden = std::numeric_limits<float>::infinity();
// How many times longer a path may be to stay out of a cell that is only just allowed.
constexpr double kNearCost = 10.0;
// Ignore a smaller change in cost, so sensor noise does not restart the search.
constexpr double kCostDeadband = 1.0;
// The robot steers for a point this far along the path. Last season used five 0.05 m cells.
constexpr double kLookahead = 0.3;  // m
// Speed on arrival as a part of max_speed.
constexpr double kArrivalSpeed = 0.2;
// A goal too close to an obstacle moves to the nearest allowed place, by up to this.
constexpr double kGoalShift = 0.25;  // m
// How far to look for a way out when the robot stands too close to an obstacle.
constexpr double kWayOut = 1.5;  // m

void require(bool ok, const char* message) {
  if (!ok) throw std::invalid_argument(message);
}

const Params& valid(const Params& p) {
  require(p.robot_radius > 0.0 && p.safety_margin > 0.0, "robot_radius and safety_margin must be positive");
  require(p.max_speed > 0.0 && p.max_acceleration > 0.0, "max_speed and max_acceleration must be positive");
  require(p.braking_deceleration > 0.0 && p.latency >= 0.0, "braking_deceleration must be positive and latency not negative");
  require(p.slow_down_distance > 0.0 && p.arrival_tolerance > 0.0, "slow_down_distance and arrival_tolerance must be positive");
  return p;
}

}  // namespace

const char* describe(Status status) {
  switch (status) {
    case Status::kIdle: return "waiting for a map and a goal";
    case Status::kDriving: return "driving";
    case Status::kArrived: return "arrived";
    case Status::kOffMap: return "stopped: the robot is outside the map";
    case Status::kGoalBlocked: return "stopped: the goal is outside the map or too close to an obstacle";
    case Status::kUnreachable: return "stopped: no path to the goal";
    case Status::kBoxedIn: return "stopped: too close to an obstacle, and no way from here to the goal";
  }
  return "";
}

Navigator::Navigator(const Params& p)
    : params_(valid(p)), pid_(p.velocity, p.max_speed, p.max_acceleration) {}

void Navigator::setParams(const Params& p) {
  const Params before = std::exchange(params_, valid(p));
  pid_.tune(p.velocity, p.max_speed, p.max_acceleration);
  if (!map_ || (p.robot_radius == before.robot_radius && p.safety_margin == before.safety_margin)) return;
  for (int i = 0; i < info().size(); ++i) map_->search.setCost(i, cellCost(map_->clearance[i]));
}

void Navigator::setMap(const GridInfo& info, const std::vector<int8_t>& occupancy) {
  DistanceField fixed = distanceField(info, occupancy);
  std::vector<float> clearance = fixed.distance;
  map_.emplace(Map{std::move(fixed), std::move(clearance), DStarLite(info), {}});
  for (int i = 0; i < info.size(); ++i) map_->search.setCost(i, cellCost(map_->clearance[i]));
  if (goal_) setGoal(*goal_);
}

void Navigator::setGoal(const Eigen::Vector2d& goal) {
  goal_ = goal;
  arrived_ = false;
  pid_.reset();
  target_ = goal;
  if (map_ && info().contains(info().cellAt(goal))) map_->search.setGoal(info().cellAt(goal));
}

bool Navigator::chooseTarget() {
  if (clearanceAt(target_) >= params_.robot_radius) return true;
  const int reach = static_cast<int>(kGoalShift / info().resolution) + 1;
  const Cell middle = info().cellAt(*goal_);
  double nearest = kGoalShift;
  std::optional<Cell> best;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const Cell c{middle.x + dx, middle.y + dy};
      const double distance = (info().center(c) - *goal_).norm();
      if (distance >= nearest || clearanceAt(info().center(c)) < params_.robot_radius) continue;
      nearest = distance;
      best = c;
    }
  }
  if (!best) return false;
  target_ = info().center(*best);
  map_->search.setGoal(*best);
  return true;
}

float Navigator::cellCost(float clearance) const {
  if (clearance < params_.robot_radius) return kForbidden;
  const double inside = 1.0 - (clearance - params_.robot_radius) / params_.safety_margin;
  return static_cast<float>(1.0 + kNearCost * std::clamp(inside, 0.0, 1.0));
}

void Navigator::setClearance(int index, float clearance) {
  if (map_->clearance[index] == clearance) return;
  map_->clearance[index] = clearance;
  const float before = map_->search.cost(index);
  const float after = cellCost(clearance);
  // An infinite cost on one side only must always get through.
  if (std::isinf(before) != std::isinf(after) || std::abs(after - before) > kCostDeadband) {
    map_->search.setCost(index, after);
  }
}

void Navigator::setLive(const DistanceField& field, const Eigen::Isometry2d& odom_from_map) {
  if (!map_) return;
  const std::vector<float>& fixed = map_->fixed.distance;
  const std::vector<int> before = std::move(map_->live);
  map_->live.clear();

  // The part of the map that the field covers.
  const GridInfo& live = field.info;
  const Eigen::Vector2d size = live.resolution * Eigen::Vector2d(live.width, live.height);
  const Eigen::Vector2d middle = odom_from_map.inverse() * Eigen::Vector2d(live.origin + size / 2);
  const Eigen::Vector2d reach = Eigen::Vector2d::Constant(size.norm() / 2);
  const Cell low = info().cellAt(middle - reach);
  const Cell high = info().cellAt(middle + reach);

  for (int y = std::max(0, low.y); y <= std::min(info().height - 1, high.y); ++y) {
    for (int x = std::max(0, low.x); x <= std::min(info().width - 1, high.x); ++x) {
      const Cell c = live.cellAt(odom_from_map * info().center({x, y}));
      if (!live.contains(c)) continue;
      const int i = info().index({x, y});
      const float distance = field.distance[live.index(c)];
      if (distance >= fixed[i]) continue;
      setClearance(i, distance);
      map_->live.push_back(i);
    }
  }
  // Cells that no live obstacle is near any more. Both lists are in rising order.
  auto kept = map_->live.begin();
  for (const int i : before) {
    while (kept != map_->live.end() && *kept < i) ++kept;
    if (kept == map_->live.end() || *kept != i) setClearance(i, fixed[i]);
  }
}

float Navigator::clearanceAt(const Eigen::Vector2d& p) const {
  const Cell c = info().cellAt(p);
  return info().contains(c) ? map_->clearance[info().index(c)] : 0.0f;
}

double Navigator::requiredClearance(double here) const {
  // Half a cell of slack for moving along an obstacle on a grid. Never zero: that is an obstacle.
  return std::min(params_.robot_radius, std::max(here - info().resolution / 2, 1e-3));
}

bool Navigator::plan(Cell start, double required, std::vector<Cell>& path) {
  if (map_->clearance[info().index(start)] >= params_.robot_radius) {
    if (!map_->search.plan(start)) return false;
    path = map_->search.path(start);
    return !path.empty();
  }
  // Too close to an obstacle. Go to the nearest allowed cell that has a path to the goal.
  std::map<int, std::pair<double, int>> reached;  // cell: distance, previous cell
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  const int first = info().index(start);
  reached[first] = {0.0, first};
  queue.emplace(0.0, first);
  const auto passable = [&](Cell c) {
    return info().contains(c) && map_->clearance[info().index(c)] >= required;
  };
  while (!queue.empty()) {
    const auto [distance, u] = queue.top();
    queue.pop();
    if (distance > reached[u].first) continue;
    const Cell c = info().cell(u);
    if (map_->clearance[u] >= params_.robot_radius && map_->search.plan(c)) {
      std::vector<Cell> way_out;
      for (int i = u; i != first; i = reached[i].second) way_out.push_back(info().cell(i));
      way_out.push_back(start);
      path.assign(way_out.rbegin(), way_out.rend());
      const std::vector<Cell> rest = map_->search.path(c);
      if (rest.empty()) return false;
      path.insert(path.end(), rest.begin() + 1, rest.end());
      return true;
    }
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const Cell n{c.x + dx, c.y + dy};
        if (n == c || !passable(n)) continue;
        if (dx != 0 && dy != 0 && !(passable({c.x, n.y}) && passable({n.x, c.y}))) continue;
        const double d = distance + info().resolution * std::hypot(dx, dy);
        if (d > kWayOut) continue;
        const int i = info().index(n);
        const auto it = reached.find(i);
        if (it != reached.end() && it->second.first <= d) continue;
        reached[i] = {d, u};
        queue.emplace(d, i);
      }
    }
  }
  return false;
}

double Navigator::freeDistance(const Eigen::Vector2d& from, const Eigen::Vector2d& direction,
                               double length, double required) const {
  const double step = info().resolution / 2;
  for (double s = step; s < length + step; s += step) {
    if (clearanceAt(from + direction * std::min(s, length)) < required) return s - step;
  }
  return length;
}

double Navigator::brakingDistance(double speed) const {
  return speed * params_.latency + speed * speed / (2 * params_.braking_deceleration);
}

Eigen::Vector2d Navigator::brake(const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
                                 double required) const {
  const double speed = velocity.norm();
  if (speed < 1e-6) return Eigen::Vector2d::Zero();
  const Eigen::Vector2d direction = velocity / speed;
  const double wanted = brakingDistance(speed);
  const double free = freeDistance(position, direction, wanted, required);
  if (free >= wanted) return velocity;
  // The speed whose braking distance is `free`.
  const double a = params_.braking_deceleration, t = params_.latency;
  return direction * (a * (std::sqrt(t * t + 2 * free / a) - t));
}

Navigator::Step Navigator::step(const Eigen::Vector2d& position, const Eigen::Vector2d& velocity,
                                double stamp) {
  Step result;
  const auto stopped = [&](Status status) {
    stop();
    result.status = status;
    return result;
  };
  if (!map_ || !goal_) return stopped(Status::kIdle);
  const double to_goal = (target_ - position).norm();
  if (arrived_ || to_goal < params_.arrival_tolerance) {
    arrived_ = true;
    return stopped(Status::kArrived);
  }
  const Cell start = info().cellAt(position);
  if (!info().contains(start)) return stopped(Status::kOffMap);
  if (!chooseTarget()) return stopped(Status::kGoalBlocked);

  const double here = clearanceAt(position);
  const double required = requiredClearance(here);
  std::vector<Cell> cells;
  if (!plan(start, required, cells)) {
    return stopped(here < params_.robot_radius ? Status::kBoxedIn : Status::kUnreachable);
  }
  result.path.push_back(position);
  for (size_t i = 1; i + 1 < cells.size(); ++i) result.path.push_back(info().center(cells[i]));
  result.path.push_back(target_);

  // Steer for the furthest point within the lookahead that a straight line reaches. The next cell
  // always is one, because the search never cuts a corner.
  Eigen::Vector2d ahead = result.path[1];
  double along = (ahead - position).norm();
  for (size_t i = 2; i < result.path.size(); ++i) {
    along += (result.path[i] - result.path[i - 1]).norm();
    if (along > kLookahead) break;
    const Eigen::Vector2d line = result.path[i] - position;
    const double length = line.norm();
    if (length < 1e-6 || freeDistance(position, line / length, length, required) < length) break;
    ahead = result.path[i];
  }
  const Eigen::Vector2d direction = (ahead - position).normalized();
  const double near = std::min(1.0, to_goal / params_.slow_down_distance);
  const double speed = params_.max_speed * (kArrivalSpeed + (1.0 - kArrivalSpeed) * near);

  result.velocity = brake(position, pid_.update(direction * speed, velocity, stamp), required);
  pid_.setOutput(result.velocity);
  result.status = Status::kDriving;
  return result;
}

std::vector<int8_t> Navigator::costmap() const {
  std::vector<int8_t> data(info().size());
  for (int i = 0; i < info().size(); ++i) {
    const float cost = map_->search.cost(i);
    data[i] = std::isinf(cost) ? 100 : static_cast<int8_t>((cost - 1.0) / kNearCost * 90.0);
  }
  return data;
}

}  // namespace nav_planner
