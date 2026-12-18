#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace apexnav_planner {

// Only observed ground cells contribute negative occupancy evidence. Do not
// carve a ray from the lens to the floor through a blind spot or a drop.
class GroundSupport {
public:
  std::vector<int> visible;
  // Measured low surfaces remain distinct from unseen space, including
  // inside the operator-checked startup footprint used by the executor.
  std::vector<unsigned char> uncertain;
  std::vector<int> observed_unknown;

  template<class Cloud>
  void update(const Cloud& points, const Eigen::Vector2d& origin, double resolution,
              int nx, int ny, double max_height, bool height20=false) {
    visible.clear();
    observed_unknown.clear();
    if (height20) uncertain.resize(nx*ny, 0);
    else uncertain.clear();
    std::vector<unsigned char> cells(nx*ny, 0);
    const double inv = 1./resolution;
    for (const auto& p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z > max_height)
        continue;
      const double x=(p.x-origin.x())*inv, y=(p.y-origin.y())*inv;
      if (x<0 || x>=nx || y<0 || y>=ny) continue;
      auto& cell = cells[static_cast<int>(x)*ny+static_cast<int>(y)];
      if (height20) {
        // Classify before downsampling. Mixed columns must not erase a low
        // object simply because some pixels also hit the floor.
        if (std::abs(p.z) <= .04) {
          if (!cell) cell=1;
        } else if (p.z <= .20f) {
          cell=2;
        } else if (cell!=2) {
          cell=3;  // The obstacle filter decides if this high hit is reliable.
        }
        continue;
      }
      // One valid floor return suffices. Mixed cells with a raised edge
      // or drop take precedence, independent of the order of the points.
      if (std::abs(p.z) <= .04 && !cell) cell=1;
      else if (std::abs(p.z) > .065) cell=2;
    }
    for (int i=0;i<nx*ny;++i) {
      if (cells[i]==1) {
        visible.push_back(i);
        if (height20) uncertain[i]=0;
      } else if (height20 && cells[i]==2) {
        observed_unknown.push_back(i);
        uncertain[i]=1;
      }
    }
  }
};

inline Eigen::Vector2d medianXY(std::vector<Eigen::Vector2d> points) {
  Eigen::Vector2d result;
  auto mid=points.begin()+points.size()/2;
  for (int i=0;i<2;++i) {
    std::nth_element(points.begin(),mid,points.end(),
        [i](const auto& a,const auto& b){return a[i]<b[i];});
    result[i]=(*mid)[i];
  }
  return result;
}

// One instance per associated object and episode. Estimate from the original
// mask samples before voxelization changes the weight of the background.
class MeasuredTarget {
  struct Sample { int64_t stamp; Eigen::Vector2d xy; };
  std::deque<Sample> history_;
public:
  template<class Cloud>
  void observe(const Cloud& cloud, int64_t stamp) {
    if (stamp<=0 || (!history_.empty() && stamp<=history_.back().stamp)) return;
    std::vector<Eigen::Vector2d> points;
    for (const auto& p:cloud)
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
        points.emplace_back(p.x,p.y);
    if (points.size()<24) return;
    const auto center=medianXY(points);
    std::vector<Eigen::Vector2d> inliers;
    for (const auto& p:points) if ((p-center).norm()<=.22) inliers.push_back(p);
    if (inliers.size()<20 || inliers.size()*2<=points.size()) return;
    history_.push_back({stamp,medianXY(inliers)});
    if (history_.size()>5) history_.pop_front();
  }

  bool estimate(int64_t now, Eigen::Vector2d& target, bool for_stop) const {
    if (history_.empty() || now<history_.back().stamp) return false;
    if (now-history_.back().stamp > (for_stop ? 2000000000LL : 15000000000LL)) return false;
    std::vector<Eigen::Vector2d> consistent;
    for (const auto& p:history_) {
      if (now-p.stamp > (for_stop ? 3500000000LL : 18000000000LL)) continue;
      if ((p.xy-history_.back().xy).norm()<=.15) consistent.push_back(p.xy);
    }
    if (consistent.size()<2) return false;
    target=medianXY(consistent);
    return target.allFinite();
  }
};
}  // namespace apexnav_planner
