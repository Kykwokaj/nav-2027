#pragma once

#include <functional>
#include <queue>
#include <utility>
#include <vector>

#include "nav_planner/grid.hpp"

namespace nav_planner {

/// D* Lite on an 8-connected grid. It searches from the goal, so the start may move for free, and
/// a changed cell repairs only the part of the search it affects.
///
/// Stepping from one cell to the next costs the distance in metres times the mean of both cells'
/// costs. A cell with infinite cost is forbidden, and so is cutting its corner on a diagonal.
class DStarLite {
 public:
  explicit DStarLite(const GridInfo& info);

  void setGoal(Cell goal);
  /// `cost` is at least 1, or infinite.
  void setCost(int index, float cost);
  float cost(int index) const { return cost_[index]; }

  /// Bring the search up to date for this start. False when the goal cannot be reached.
  bool plan(Cell start);
  /// Path cost from a cell that plan() accepted.
  double distance(Cell start) const { return g_[info_.index(start)]; }
  /// Cells from `start` to the goal, both included. Call after plan(start) returned true.
  std::vector<Cell> path(Cell start) const;

 private:
  double stepCost(Cell from, int direction) const;
  void updateVertex(Cell c);
  void updateAround(Cell c);
  void push(int index);
  void rebuildQueue();

  using Entry = std::pair<double, int>;  // key, cell index
  using Queue = std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>;

  GridInfo info_;
  int goal_ = -1;
  std::vector<float> cost_;
  std::vector<double> g_;
  std::vector<double> rhs_;
  Queue queue_;
  // The key each cell is queued with, or -1. Queue entries with another key are out of date.
  std::vector<double> queued_key_;
};

}  // namespace nav_planner
