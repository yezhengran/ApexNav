#pragma once
#include <exploration_manager/body_route.h>
#include <chrono>

namespace apexnav_planner {

// Local visibility search on the physical grid. Each expansion includes
// the incoming heading, the axle pivot and the full translating rectangle.
// The guide is the grid planner's proposed path. Never move its endpoint.
struct SweptSearch {
  using Point=BodyRoute::Point;
  using Cell=BodyRoute::Cell;
  using Path=std::vector<Point>;
  using Clock=std::chrono::steady_clock;
  const BodyRoute& body;
  Clock::time_point deadline=Clock::now()+std::chrono::milliseconds(45);
  int checked=0, detours=0;

  static double angle(Point d) { return std::atan2(d.y(),d.x()); }

  // A measured rejection must not immediately reissue the same command.
  // A blocked pivot additionally rules out first turns toward that side.
  struct Block {
    double bearing;
    int turn;
    bool avoid;
    bool permits(double heading,double yaw) const {
      if (!avoid) return true;
      if (std::abs(std::remainder(heading-bearing,2*M_PI))<.15) return false;
      return !turn || turn*std::remainder(heading-yaw,2*M_PI)<-.10;
    }
  };

  Path connect(const Point& base,double yaw,const Path& guide,Block block={0.,0,false}) {
    if (!body.center_free || guide.size()<2 || !base.allFinite() || !std::isfinite(yaw)) return {};
    const Point goal=guide.back();
    const double distance=(goal-base).norm();
    if (!goal.allFinite() || distance<.08 || distance>20. ||
        !body.center_free(body.index(base)) || !body.center_free(body.index(goal))) return {};
    for (const auto& p:guide) if (!p.allFinite() || (p-base).norm()>20.) return {};
    const auto first=[&](Point p) { return block.permits(angle(p-base),yaw); };
    if (!block.avoid && (guide.front()-base).norm()<.001 && body.path(base,yaw,guide)) return guide;
    if (Clock::now()>=deadline) return {};
    if (first(goal) && body.leg(base,yaw,goal)) return {base,goal};

    // Search alternate first legs on both sides of the chord, and around
    // the guide's corners. Rejoin the guide for multi-turn passages.
    const Point u=(goal-base)/distance, v(-u.y(),u.x());
    struct Bend { double cost; Point mid; size_t next; };
    std::vector<Bend> bends;
    const auto add=[&](Point p,size_t next) {
      const Cell c=body.index(p);
      const Point mid=body.origin+body.res*(c.cast<double>()+Point(.5,.5));
      const double a=(mid-base).norm(),b=(guide[next]-mid).norm();
      if (a<.22 || b<.20 || !first(mid) || !body.center_free(c)) return;
      bends.push_back({a+b+(guide[next]-goal).norm(),mid,next});
    };
    const size_t end=guide.size()-1;
    for (double t : {.5,.25,.75,.125,.875,.375,.625})
      for (double lateral : {.10,.20,.30,.45,.60,.80,1.})
        for (int sign : {-1,1}) add(base+t*(goal-base)+sign*lateral*v,end);
    for (size_t i=1;i<end && i<=12;++i) {
      for (int step : {0,1,2,3,5,8}) {
        for (Point dir : {Point(1,0),Point(-1,0),Point(0,1),Point(0,-1)}) {
          const Point mid=guide[i]+body.res*step*dir;
          add(mid,end);
          if (i+1!=end) add(mid,i+1);
          if (!step) break;
        }
      }
    }
    std::stable_sort(bends.begin(),bends.end(),[](const Bend& a,const Bend& b){return a.cost<b.cost;});
    int budget=128;
    for (const auto& bend:bends) {
      if (--budget<0 || Clock::now()>=deadline) break;
      ++checked;
      const Point mid=bend.mid;
      if (!body.centerLine(mid,guide[bend.next]) || !body.leg(base,yaw,mid)) continue;
      if (!body.path(mid,angle(mid-base),guide,bend.next)) continue;
      Path result{base,mid};
      result.insert(result.end(),guide.begin()+bend.next,guide.end());
      ++detours;
      return result;
    }
    return {};
  }
};
}  // namespace apexnav_planner
