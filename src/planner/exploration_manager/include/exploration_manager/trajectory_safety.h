#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace apexnav_planner {

// Test the complete time window, including its endpoint and the current pose.
// The world origin has no privileged collision-free area.
template <class Position, class IsFree>
bool trajectoryWindowSafe(Position position, IsFree is_free, double start,
    double duration, double horizon = 2.5, double step = 0.1) {
  if (!std::isfinite(start) || !std::isfinite(duration) || !std::isfinite(horizon) ||
      !std::isfinite(step) || start < 0 || duration < start || horizon <= 0 || step <= 0)
    return false;
  const double end = std::min(duration, start + horizon);
  const double intervals = std::ceil((end - start) / step);
  if (!std::isfinite(intervals) || intervals > 10000) return false;
  for (int i = 0; i <= static_cast<int>(intervals); ++i) {
    const double t = std::min(end, start + i * step);
    const Eigen::Vector2d point = position(t);
    if (!point.allFinite() || !is_free(point)) return false;
  }
  return true;
}

}  // namespace apexnav_planner
