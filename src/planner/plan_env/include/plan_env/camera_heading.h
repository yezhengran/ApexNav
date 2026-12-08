#pragma once
#include <Eigen/Geometry>
#include <cmath>

namespace apexnav_planner {
// Optical camera forward is +Z; base/body forward is +X. The legacy Euler
// heading is retained for simulation, whose convention is already frozen.
inline double cameraMapHeading(const Eigen::Matrix3d& rotation, bool physical) {
  if (physical) return std::atan2(rotation(1, 2), rotation(0, 2));
  return rotation.eulerAngles(2, 1, 0)[0];
}
}  // namespace apexnav_planner
