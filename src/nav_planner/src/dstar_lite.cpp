#include "nav_planner/dstar_lite.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nav_planner {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int kDx[8] = {1, 0, -1, 0, 1, -1, -1, 1};
constexpr int kDy[8] = {0, 1, 0, -1, 1, -1, 1, -1};
constexpr double kNotQueued = -1.0;

}  // namespace

DStarLite::DStarLite(const GridInfo& info)
    : info_(info),
      cost_(info.size(), 1.0f),
      g_(info.size(), kInf),
      rhs_(info.size(), kInf),
      queued_key_(info.size(), kNotQueued) {}

void DStarLite::setGoal(Cell goal) {
  std::fill(g_.begin(), g_.end(), kInf);
  std::fill(rhs_.begin(), rhs_.end(), kInf);
  std::fill(queued_key_.begin(), queued_key_.end(), kNotQueued);
  queue_ = Queue();
  goal_ = info_.index(goal);
  rhs_[goal_] = 0.0;
  push(goal_);
}

void DStarLite::setCost(int index, float cost) {
  if (cost_[index] == cost) return;
  cost_[index] = cost;
  if (goal_ < 0) return;
  // The change also reaches the edges between two neighbours, through the corner rule.
  const Cell c = info_.cell(index);
  updateVertex(c);
  updateAround(c);
}

double DStarLite::stepCost(Cell from, int direction) const {
  const Cell to{from.x + kDx[direction], from.y + kDy[direction]};
  if (!info_.contains(to)) return kInf;
  const double mean = 0.5 * (double(cost_[info_.index(from)]) + cost_[info_.index(to)]);
  if (direction < 4) return mean * info_.resolution;
  if (std::isinf(cost_[info_.index({from.x, to.y})]) ||
      std::isinf(cost_[info_.index({to.x, from.y})])) {
    return kInf;
  }
  return mean * info_.resolution * M_SQRT2;
}

void DStarLite::updateVertex(Cell c) {
  const int index = info_.index(c);
  if (index != goal_) {
    double best = kInf;
    if (!std::isinf(cost_[index])) {
      for (int d = 0; d < 8; ++d) {
        const Cell n{c.x + kDx[d], c.y + kDy[d]};
        if (!info_.contains(n) || g_[info_.index(n)] >= best) continue;
        best = std::min(best, stepCost(c, d) + g_[info_.index(n)]);
      }
    }
    rhs_[index] = best;
  }
  if (g_[index] == rhs_[index]) {
    queued_key_[index] = kNotQueued;
  } else {
    push(index);
  }
}

void DStarLite::updateAround(Cell c) {
  for (int d = 0; d < 8; ++d) {
    const Cell n{c.x + kDx[d], c.y + kDy[d]};
    if (info_.contains(n)) updateVertex(n);
  }
}

void DStarLite::push(int index) {
  const double key = std::min(g_[index], rhs_[index]);
  if (queued_key_[index] == key) return;
  queued_key_[index] = key;
  queue_.emplace(key, index);
}

void DStarLite::rebuildQueue() {
  std::vector<Entry> entries;
  for (int i = 0; i < info_.size(); ++i) {
    if (queued_key_[i] != kNotQueued) entries.emplace_back(queued_key_[i], i);
  }
  queue_ = Queue(std::greater<Entry>(), std::move(entries));
}

bool DStarLite::plan(Cell start) {
  if (goal_ < 0 || !info_.contains(start)) return false;
  const int s = info_.index(start);
  if (std::isinf(cost_[s]) || std::isinf(cost_[goal_])) return false;

  // Changes beyond the start leave out-of-date entries that are never popped.
  if (queue_.size() > 4u * info_.size()) rebuildQueue();

  while (!queue_.empty()) {
    const auto [key, u] = queue_.top();
    if (queued_key_[u] != key) {
      queue_.pop();
      continue;
    }
    if (g_[s] == rhs_[s] && key >= g_[s]) break;
    queue_.pop();
    queued_key_[u] = kNotQueued;
    const Cell c = info_.cell(u);
    if (g_[u] > rhs_[u]) {
      g_[u] = rhs_[u];
    } else {
      g_[u] = kInf;
      updateVertex(c);
    }
    updateAround(c);
  }
  return !std::isinf(g_[s]);
}

std::vector<Cell> DStarLite::path(Cell start) const {
  std::vector<Cell> cells{start};
  Cell c = start;
  while (info_.index(c) != goal_) {
    double best = kInf;
    Cell next = c;
    for (int d = 0; d < 8; ++d) {
      const Cell n{c.x + kDx[d], c.y + kDy[d]};
      if (!info_.contains(n)) continue;
      const double value = stepCost(c, d) + g_[info_.index(n)];
      if (value < best) {
        best = value;
        next = n;
      }
    }
    // Every step gets closer, so this loop ends. No step that does means a bug in the search.
    if (g_[info_.index(next)] >= g_[info_.index(c)]) return {};
    cells.push_back(next);
    c = next;
  }
  return cells;
}

}  // namespace nav_planner
