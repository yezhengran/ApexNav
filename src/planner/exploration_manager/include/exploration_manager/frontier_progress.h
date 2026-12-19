#pragma once

#include <exploration_manager/approach_stability.h>
#include <limits>

namespace apexnav_planner {

// Route heartbeats and safety checks continue while the exploration goal
// stays fixed. Never apply this policy to semantic or final approach routes.
struct FrontierProgress {
  using Point = Eigen::Vector2d;
  enum Result { KEEP, REACHED, INVALID, STALLED };
  std::vector<Point> path;
  bool active=false, turning=false;
  double heading=0., since=0., remaining=0., yaw_at_check=0.;

  void reset() { *this=FrontierProgress{}; }

  void start(const std::vector<Point>& points, bool face, double target_yaw,
             double yaw, double now) {
    reset();
    if (!face && points.size()<2) return;
    active=true;
    turning=face;
    heading=target_yaw;
    since=now;
    yaw_at_check=yaw;
    path=points;
    for (size_t i=1;i<path.size();++i) remaining+=(path[i]-path[i-1]).norm();
  }

  template<class Clear>
  Result check(const Point& base, double yaw, double now, double window, Clear clear, double arrival=.08) {
    if (!active || !base.allFinite() || !std::isfinite(yaw) || !std::isfinite(now) ||
        now<since || !(window>0.)) return INVALID;
    if (turning) {
      if (std::abs(std::remainder(heading-yaw,2*M_PI))<=.08) return REACHED;
    } else if ((path.back()-base).norm() < arrival) {
      return REACHED;  // Same endpoint tolerance as the physical follower.
    }
    double left=0.;
    if (!turning) {
      // Same nearest-segment projection as lookahead(). An obstacle behind
      // the base must not invalidate the untraversed suffix.
      double best=std::numeric_limits<double>::infinity();
      size_t next=0;
      Point closest=Point::Zero();
      for (size_t i=1;i<path.size();++i) {
        const Point d=path[i]-path[i-1];
        const double t=d.squaredNorm()>0. ?
            std::clamp((base-path[i-1]).dot(d)/d.squaredNorm(),0.,1.) : 0.;
        const Point q=path[i-1]+t*d;
        const double error=(q-base).squaredNorm();
        if (error<best) { best=error; next=i; closest=q; }
      }
      if (!next || best>.15*.15) return INVALID;
      std::vector<Point> suffix{base,closest};
      suffix.insert(suffix.end(),path.begin()+next,path.end());
      if (!clear(suffix)) return INVALID;
      for (size_t i=2;i<suffix.size();++i) left+=(suffix[i]-suffix[i-1]).norm();
    }
    if (now-since>=window) {
      const double angle=std::abs(std::remainder(yaw-yaw_at_check,2*M_PI));
      if (remaining-left<.025 && angle<.08) return STALLED;
      since=now;
      remaining=left;
      yaw_at_check=yaw;
    }
    return KEEP;
  }
};

}  // namespace apexnav_planner
