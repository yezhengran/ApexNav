#pragma once
#include <exploration_manager/approach_stability.h>
#include <exploration_manager/swept_search.h>
#include <algorithm>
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
  using ViewScore = std::function<double(const Point&,double)>;
  std::vector<Point> rejected;
  Point goal=Point::Zero();
  bool active=false, turning=false, needs_turn=false, looked_back=false;
  double heading=0.;
  int attempts=0;
  int preferred_turn=0;  // +1 left, -1 right, for the next recovery only.
  SweptSearch::Path pending;
  SweptSearch::Block blocked_leg{0.,0,false};
  int same_goal_attempts=0;

  bool retry(const SweptSearch::Path& guide, double bearing, int turn, bool measured) {
    if (guide.size()<2 || !guide.back().allFinite() || !std::isfinite(bearing)) return false;
    if ((goal-guide.back()).norm()>.08) same_goal_attempts=0;
    if (same_goal_attempts>=2) return false;
    ++same_goal_attempts;
    goal=guide.back();
    pending=guide;
    blocked_leg={bearing,turn,measured};
    active=turning=false;
    return true;
  }

  SweptSearch::Path retryPath(SweptSearch& search,const Point& base,double yaw) {
    if (pending.empty()) return {};
    auto path=search.connect(base,yaw,pending,blocked_leg);
    pending.clear();
    if (path.empty()) reject(goal,blocked_leg.turn);
    else {
      active=true;
      needs_turn=turning=false;
      preferred_turn=0;
    }
    return path;
  }

  bool excluded(const Point& p) const {
    for (const auto& banned:rejected) if ((p-banned).norm()<.55) return true;
    return false;
  }
  void reject(const Point& end, int blocked_turn=0) {
    preferred_turn=blocked_turn>0 ? -1 : (blocked_turn<0 ? 1 : 0);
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
                          const InflationQuery& inflated={},
                          const std::function<bool(const Cell&)>& visited_only={},
                          const std::function<bool(const std::vector<Point>&)>& feasible={},
                          SweptSearch* search=nullptr,const Point* focus=nullptr,
                          const ViewScore& view_score={}) {
    if (focus && (!focus->allFinite() || !inflated || !search)) return {};
    if (view_score && (focus || !inflated || !search || !feasible)) return {};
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
    const int side=needs_turn ? preferred_turn : 0;
    std::vector<std::pair<double,int>> candidates;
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
      if (!view_score && active && (inflated ? index(goal)==c : (goal-p).norm()<.4*res)) {
        best=k;
        retaining=true;
        break;
      }
      // Pose-only cells connect paths but provide no new view boundary.
      if (visited_only && visited_only(c)) continue;
      // A known observation pose need not border unknown space. Reuse the
      // connected component, exclusions, path simplification and swept search.
      if (view_score) {
        if (k==root || (p-base).norm()<.08) continue;
        const double value=view_score(p,res*g);
        if (!std::isfinite(value)) continue;
        candidates.emplace_back(value,k);
        if (value>score) {score=value;best=k;}
        continue;
      }
      if ((p-base).norm()<(inflated ? frontier_view_gap+.16 : .32)) continue;
      int gain=0;
      for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y)
        if (unknown(c+Cell(x,y))) ++gain;
      if (!gain) continue;
      const Point d=p-base;
      const double diff=std::abs(std::remainder(std::atan2(d.y(),d.x())-yaw,2.*M_PI));
      if (needs_turn && diff<.8) continue;
      // Only the ranking changes. The candidate can be far beyond the
      // observed map, but the robot must still reach a real, free frontier.
      const double value=focus ? -(p-*focus).norm()-.08*res*cost[k]+.02*gain-.04*diff :
          .12*gain-res*cost[k]+(needs_turn && !side ? .35 : -.12)*diff;
      if (side || feasible || search) candidates.emplace_back(value,k);
      if (value>score) {score=value;best=k;}
    }
    if (best<0) return {};
    if (retaining) candidates={{score,best}};
    else if (!side && !feasible && !search) candidates.emplace_back(score,best);
    else std::stable_sort(candidates.begin(),candidates.end(),
        [](const auto& a,const auto& b){return a.first>b.first;});
    // The frontier bearing can disagree with the first leg around a corner.
    // Check the actual simplified path. Bound work on a highly fragmented map.
    size_t tested=0;
    for (const auto& candidate : candidates) {
      if (++tested>64) break;
      const int dest=candidate.second;
      std::vector<Point> backward;
      for (int k=dest;k!=root;k=parent[k]) backward.push_back(point(k));
      if (inflated && retaining && !backward.empty()) backward.front()=goal;
      auto path=simplifyGridPath(base,backward,res,index,free,inflated);
      if (!view_score && inflated && !retaining && !trimFrontierView(path,point(dest))) continue;
      if (path.size()<2) continue;
      if (focus) {
        // Compare the actual trimmed observation pose, not the unknown edge.
        const double after=(path.back()-*focus).norm();
        if (after<.72 || after>(base-*focus).norm()-.20 || excluded(path.back())) continue;
      }
      if (search) {
        path=search->connect(base,yaw,path);
        if (path.empty()) continue;
      }
      if (side) {
        const Point first=path[1]-base;
        const double turn=side*std::remainder(std::atan2(first.y(),first.x())-yaw,2.*M_PI);
        if (!(turn>.35 && turn<M_PI-.12)) continue;
      }
      if (feasible && !feasible(path)) continue;
      if ((goal-path.back()).norm()>.08) same_goal_attempts=0;
      active=true;
      goal=path.back();
      return path;
    }
    return {};
  }
};
}  // namespace apexnav_planner
