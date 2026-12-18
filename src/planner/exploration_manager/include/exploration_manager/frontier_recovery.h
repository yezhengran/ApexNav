#pragma once
#include <exploration_manager/approach_stability.h>
#include <queue>
#include <tuple>
#include <limits>

namespace apexnav_planner {

// A frontier is an observation target. Leave room for the front overhang,
// the executor's margin and two map cells before the unobserved boundary.
// Trim along the planned path, never by reversing the base or cutting a corner.
constexpr double frontier_view_gap=.40;
inline bool trimFrontierView(std::vector<Eigen::Vector2d>& path, Eigen::Vector2d boundary)
{
  while (path.size()>=2) {
    const Eigen::Vector2d b=path.back(), a=path[path.size()-2];
    if ((b-boundary).norm()>=frontier_view_gap) return true;
    if ((a-boundary).norm()>=frontier_view_gap) {
      // Bisect the segment ending inside the observation radius.
      double lo=0., hi=1.;
      for (int i=0;i<16;++i) {
        const double t=.5*(lo+hi);
        if ((a+t*(b-a)-boundary).norm()>=frontier_view_gap) lo=t;
        else hi=t;
      }
      path.back()=a+lo*(b-a);
      if ((path.back()-a).norm()>1e-5) return true;
    }
    path.pop_back();
  }
  path.clear();
  return false;
}

// Frontier recovery is bounded to known connected cells. A free cell next
// to unseen floor is useful only if it is reachable under the active policy.
struct FrontierRecovery {
  using Point = Eigen::Vector2d;
  using Cell = Eigen::Vector2i;
  std::vector<Point> rejected;
  Point goal=Point::Zero();
  bool active=false, turning=false, needs_turn=false, looked_back=false;
  double heading=0.;
  int attempts=0;

  bool excluded(const Point& p) const {
    for (const auto& banned:rejected) if ((p-banned).norm()<.55) return true;
    return false;
  }
  void reject(const Point& end) {
    if (end.allFinite() && !excluded(end)) {
      rejected.push_back(end);
      if (rejected.size()>8) rejected.erase(rejected.begin());
    }
    active=turning=false;
    needs_turn=true;
  }

  template<class Free,class Unknown>
  std::vector<Point> plan(const Point& base, double yaw, const Point& origin,
                          double res, Free free, Unknown unknown,
                          const InflationQuery& inflated={}) {
    if (!base.allFinite() || !origin.allFinite() || !std::isfinite(yaw) ||
        !(res>=.02 && res<=.10)) return {};
    const auto index=[&](const Point& p)->Cell{return ((p-origin)/res).array().floor().cast<int>();};
    const Cell start=index(base);
    if (!free(start)) return {};
    const int n=std::ceil(6./res), width=2*n+1, root=n*width+n;
    const auto cell=[&](int k)->Cell{return start+Cell(k/width-n,k%width-n);};
    const auto point=[&](int k)->Point{return origin+res*(cell(k).template cast<double>().array()+.5).matrix();};
    std::vector<int> parent(width*width,-1), cost(width*width,std::numeric_limits<int>::max());
    parent[root]=root;
    cost[root]=0;
    // Stable insertion order reproduces the original BFS for unit weights.
    using Entry=std::tuple<int,int,int>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> open;
    int sequence=0;
    open.emplace(0,sequence++,root);
    int best=-1;
    bool retaining=false;
    double score=-1e9;
    while (!open.empty()) {
      const auto [g,order,k]=open.top();
      open.pop();
      if (g!=cost[k]) continue;
      const Cell c=cell(k);
      for (int step:{-1,1,-width,width}) {
        const int j=k+step;
        if (j<0 || j>=width*width || cost[j]<=g+1 || (cell(j)-c).squaredNorm()!=1 ||
            !free(cell(j))) continue;
        const int next=g+cellWeight(inflated,cell(j));
        if (next>=cost[j]) continue;
        parent[j]=k;
        cost[j]=next;
        open.emplace(next,sequence++,j);
      }
      const Point p=point(k);
      if (excluded(p)) continue;
      if (active && (inflated ? index(goal)==c : (goal-p).norm()<.4*res)) {
        best=k;
        retaining=true;
        break;
      }
      if ((p-base).norm()<(inflated ? frontier_view_gap+.16 : .32)) continue;
      int gain=0;
      for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y)
        if (unknown(c+Cell(x,y))) ++gain;
      if (!gain) continue;
      const Point d=p-base;
      const double diff=std::abs(std::remainder(std::atan2(d.y(),d.x())-yaw,2.*M_PI));
      if (needs_turn && diff<.8) continue;
      const double value=.12*gain-res*cost[k]+(needs_turn ? .35 : -.12)*diff;
      if (value>score) {score=value;best=k;}
    }
    if (best<0) return {};
    std::vector<Point> backward;
    for (int k=best;k!=root;k=parent[k]) backward.push_back(point(k));
    if (inflated && retaining && !backward.empty()) backward.front()=goal;
    auto path=simplifyGridPath(base,backward,res,index,free,inflated);
    if (inflated && !retaining && !trimFrontierView(path,point(best))) return {};
    if (path.size()<2) return {};
    active=true;
    goal=path.back();
    return path;
  }
};
}  // namespace apexnav_planner
