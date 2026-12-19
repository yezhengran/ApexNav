#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace apexnav_planner {

// Directly observed support contributes free-space evidence. Do not
// carve a ray from the lens to the floor through a blind spot or a drop.
class GroundSupport {
public:
  std::vector<int> visible;
  // Measured low surfaces remain distinct from unseen space, including
  // inside the operator-checked startup footprint used by the executor.
  enum Risk : unsigned char { NONE, UNRESOLVED, LOW_SURFACE };
  std::vector<unsigned char> uncertain;
  std::vector<bool> raw_high;
  bool observedLow(int adr) const {
    return static_cast<size_t>(adr)<uncertain.size() && uncertain[adr]==LOW_SURFACE;
  }
  std::vector<int> observed_unknown;

  template<class Cloud>
  void update(const Cloud& points, const Eigen::Vector2d& origin, double resolution,
              int nx, int ny, double max_height, bool height20=false, bool observed20=false,
              bool binary20=false, bool track_high=false, bool flat_room=false) {
    visible.clear();
    if (track_high) raw_high.assign(nx*ny,false);
    else raw_high.clear();
    observed_unknown.clear();
    if (height20) uncertain.resize(nx*ny, 0);
    else uncertain.clear();
    enum Sample : unsigned char { EMPTY, FLOOR, LOW, HIGH, BELOW };
    std::vector<unsigned char> cells(nx*ny, EMPTY);
    const double inv = 1./resolution;
    for (const auto& p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z > max_height)
        continue;
      const double x=(p.x-origin.x())*inv, y=(p.y-origin.y())*inv;
      if (x<0 || x>=nx || y<0 || y>=ny) continue;
      const int address=static_cast<int>(x)*ny+static_cast<int>(y);
      auto& cell = cells[address];
      if (track_high && p.z>.20f) raw_high[address]=true;
      if (height20) {
        // In a verified level room, discard below-floor outliers. They cast
        // no vote, cannot erase a positive obstacle and never set a veto.
        if (observed20 && p.z < -.04) {
          if (flat_room) continue;
          cell=BELOW;
        } else if (std::abs(p.z) <= .04) {
          if (!cell) cell=FLOOR;
        } else if (p.z <= .20f) {
          if (cell!=BELOW) cell=LOW;
        } else if (cell!=LOW && cell!=BELOW) {
          cell=HIGH;  // A confirmed high hit takes precedence in the mapper.
        }
        continue;
      }
      // One valid floor return suffices. Mixed cells with a raised edge
      // or drop take precedence, independent of the order of the points.
      if (std::abs(p.z) <= .04 && !cell) cell=FLOOR;
      else if (std::abs(p.z) > .065) cell=LOW;
    }
    for (int i=0;i<nx*ny;++i) {
      if (cells[i]==FLOOR) {
        visible.push_back(i);
        if (height20) uncertain[i]=NONE;
      } else if (height20 && (cells[i]==LOW || cells[i]==BELOW)) {
        // Only the old policies reset occupancy. In binary mode any valid
        // low return is a planning miss. Keep its independent clearance veto.
        if (binary20) visible.push_back(i);
        else observed_unknown.push_back(i);
        uncertain[i]=observed20 && cells[i]==LOW ? LOW_SURFACE : UNRESOLVED;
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
