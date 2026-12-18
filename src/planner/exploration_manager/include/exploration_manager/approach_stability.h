#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace apexnav_planner {

// Check every grid cell touched by a segment, including both cells at a
// diagonal transition. The live map already includes the platform inflation.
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
