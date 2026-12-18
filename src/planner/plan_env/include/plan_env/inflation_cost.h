#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <functional>

namespace apexnav_planner {

// Penalty on known free space only. Occupancy is checked independently.
using InflationQuery = std::function<bool(const Eigen::Vector2i&)>;
constexpr int inflated_weight = 3;

inline int cellWeight(const InflationQuery& inflated, const Eigen::Vector2i& cell)
{
  return inflated && inflated(cell) ? inflated_weight : 1;
}

// Integrate by distance so changing an edge's subdivision does not change
// the penalty. Endpoints may lie outside the band even if the edge crosses it.
template<class Inflated>
double weightedSegment(const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                       double resolution, Inflated inflated)
{
  const double length=(b-a).norm();
  const int count=std::max(1, static_cast<int>(std::ceil(2.*length/resolution)));
  int hits=0;
  for (int i=0;i<count;++i) {
    const Eigen::Vector2d p=a+(b-a)*((i+.5)/count);
    if (inflated(p)) ++hits;
  }
  return length*(1.+(inflated_weight-1)*static_cast<double>(hits)/count);
}

}  // namespace apexnav_planner
