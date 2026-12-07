#include "exploration_manager/trajectory_safety.h"
#include <cassert>
#include <iostream>
#include <limits>

using apexnav_planner::trajectoryWindowSafe;
using Eigen::Vector2d;

int main() {
  // A chair leg 0.3 m from the initial origin must stop the same path as one
  // at any other world coordinate. A clear parallel path remains admissible.
  for (const Vector2d offset : {Vector2d(0, 0), Vector2d(7, -3)}) {
    auto position = [offset](double t) -> Vector2d { return offset + Vector2d(.03 * t, 0); };
    auto clear = [offset](const Vector2d& p) { return (p - offset - Vector2d(.3, 0)).norm() > .01; };
    assert(!trajectoryWindowSafe(position, clear, 8, 12));
    assert(trajectoryWindowSafe(position, clear, 0, 2));
    auto parallel = [offset](double t) -> Vector2d { return offset + Vector2d(.03 * t, .2); };
    assert(trajectoryWindowSafe(parallel, clear, 8, 12));
  }
  auto path = [](double t) { return Vector2d(t, 0); };
  // The endpoint is checked even when duration is not a multiple of step.
  assert(!trajectoryWindowSafe(path, [](const Vector2d& p) { return p.x() < .25; }, 0, .25));
  assert(!trajectoryWindowSafe(path, [](const Vector2d& p) { return p.norm() > .01; }, 0, 1));
  assert(!trajectoryWindowSafe(path, [](const Vector2d&) { return false; }, 0, 1)); // Unknown/outside map.
  auto free = [](const Vector2d&) { return true; };
  assert(trajectoryWindowSafe(path, free, 1, 1));
  assert(!trajectoryWindowSafe(path, free, -1, 2));
  assert(!trajectoryWindowSafe(path, free, 2, 1));
  assert(!trajectoryWindowSafe(path, free, 0, 1, 2.5, 0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  assert(!trajectoryWindowSafe(path, free, nan, 2));
  assert(!trajectoryWindowSafe([nan](double) { return Vector2d(nan, 0); }, free, 0, 1));
  std::cout << "Trajectory safety: origin, endpoint, unknown and invalid inputs checked\n";
}
