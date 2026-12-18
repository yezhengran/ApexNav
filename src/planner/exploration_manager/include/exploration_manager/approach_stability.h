#pragma once

#include <Eigen/Core>
#include <plan_env/inflation_cost.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace apexnav_planner {

// Check every grid cell touched by a segment, including both cells at a
// diagonal transition. The caller supplies the active occupancy policy.
template<class Index, class Free>
bool approachClear(const Eigen::Vector2d& start, const std::vector<Eigen::Vector2d>& path,
                   double resolution, Index index, Free free_cell, double min_length = .35)
{
  if (path.size() < 2 || !start.allFinite() || !(resolution > 0.) ||
      (path.front()-start).norm() > .10 || (path.back()-start).norm() < min_length)
    return false;
  Eigen::Vector2d a = start;
  Eigen::Vector2i prev = index(a);
  for (const auto& b : path) {
    if (!b.allFinite()) return false;
    const int count = std::max(1, static_cast<int>(std::ceil(2.*(b-a).norm()/resolution)));
    for (int i=1; i<=count; ++i) {
      Eigen::Vector2i curr = index(a+(b-a)*(static_cast<double>(i)/count));
      for (int x=std::min(prev.x(),curr.x()); x<=std::max(prev.x(),curr.x()); ++x)
        for (int y=std::min(prev.y(),curr.y()); y<=std::max(prev.y(),curr.y()); ++y)
          if (!free_cell(Eigen::Vector2i(x,y))) return false;
      prev = curr;
    }
    a = b;
  }
  return true;
}

// Input lists the goal first, followed by its predecessors. A shortcut
// must not undo a lower-cost detour selected by either grid search.
template<class Index, class Free>
std::vector<Eigen::Vector2d> simplifyGridPath(const Eigen::Vector2d& base,
    const std::vector<Eigen::Vector2d>& backward, double res, Index index, Free free,
    const InflationQuery& inflated)
{
  using Point=Eigen::Vector2d;
  const auto cost=[&](const Point& a, const Point& b) {
    return weightedSegment(a,b,res,[&](const Point& p){return inflated(index(p));});
  };
  std::vector<Point> path{base};
  std::vector<double> cumulative(backward.size()+1,0.);
  if (inflated) {
    for (size_t i=backward.size();i>0;--i) {
      const Point& from=i==backward.size() ? base : backward[i];
      cumulative[i-1]=cumulative[i]+cost(from,backward[i-1]);
    }
  }
  size_t remaining=backward.size();
  while (remaining) {
    size_t i=0;
    for (;i<remaining;++i) {
      const Point& from=path.back();
      if (inflated && cost(from,backward[i])>cumulative[i]-cumulative[remaining]+1e-8) continue;
      if (approachClear(from,{from,backward[i]},res,index,free,0.)) break;
    }
    if (i==remaining) return {};
    path.push_back(backward[i]);
    remaining=i;
  }
  return path;
}

// Only a confirmed approach can outlive a noisy replan. Never carry a path
// across a new object, review, collision, or controller/pose interruption.
struct ApproachStability {
  enum Decision { ACCEPT, KEEP, WAIT };
  int target = -1;
  double accepted_s = 0.;
  int repeats = 0;
  bool retained = false;
  std::vector<Eigen::Vector2d> path;

  void reset() { *this = ApproachStability{}; }

  template<class Clear>
  Decision select(int confirmed, bool frontier, const std::vector<Eigen::Vector2d>& proposed,
                  double now_s, Clear clear)
  {
    const bool jitter = target >= 0 && confirmed == target && !path.empty() &&
        proposed.size() >= 2 && (path.back()-proposed.back()).norm() <= .20;
    if (target >= 0 && (frontier || jitter) && repeats < 2 &&
        now_s >= accepted_s && now_s-accepted_s <= 1.15) {
      ++repeats;
      if (!path.empty() && clear(path)) {
        retained = true;
        return KEEP;
      }
      if (frontier) {
        // A fresh obstacle invalidates this path permanently, even if a
        // subsequent grid update clears it. Wait for a newly planned path.
        path.clear();
        retained = false;
        return WAIT;
      }
    }
    reset();
    if (confirmed >= 0 && proposed.size() >= 2) {
      target = confirmed;
      path = proposed;
      accepted_s = now_s;
    }
    return ACCEPT;
  }
};

}  // namespace apexnav_planner
