#pragma once
#include <exploration_manager/approach_stability.h>
#include <queue>

namespace apexnav_planner {

// Frontier recovery is bounded to known connected cells. A free cell next
// to unseen floor is useful only if we can also reach it on the inflated map.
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
                          double res, Free free, Unknown unknown) {
    if (!base.allFinite() || !origin.allFinite() || !std::isfinite(yaw) ||
        !(res>=.02 && res<=.10)) return {};
    const auto index=[&](const Point& p)->Cell{return ((p-origin)/res).array().floor().cast<int>();};
    const Cell start=index(base);
    if (!free(start)) return {};
    const int n=std::ceil(6./res), width=2*n+1, root=n*width+n;
    const auto cell=[&](int k)->Cell{return start+Cell(k/width-n,k%width-n);};
    const auto point=[&](int k)->Point{return origin+res*(cell(k).template cast<double>().array()+.5).matrix();};
    std::vector<int> parent(width*width,-1), depth(width*width);
    parent[root]=root;
    std::queue<int> open;
    open.push(root);
    int best=-1;
    double score=-1e9;
    while (!open.empty()) {
      const int k=open.front();
      open.pop();
      const Cell c=cell(k);
      for (int step:{-1,1,-width,width}) {
        const int j=k+step;
        if (j<0 || j>=width*width || parent[j]>=0 || (cell(j)-c).squaredNorm()!=1 ||
            !free(cell(j))) continue;
        parent[j]=k;
        depth[j]=depth[k]+1;
        open.push(j);
      }
      const Point p=point(k);
      if (excluded(p)) continue;
      if (active && (goal-p).norm()<.4*res) {best=k;break;}
      if ((p-base).norm()<.32) continue;
      int gain=0;
      for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y)
        if (unknown(c+Cell(x,y))) ++gain;
      if (!gain) continue;
      const Point d=p-base;
      const double diff=std::abs(std::remainder(std::atan2(d.y(),d.x())-yaw,2.*M_PI));
      if (needs_turn && diff<.8) continue;
      const double value=.12*gain-res*depth[k]+(needs_turn ? .35 : -.12)*diff;
      if (value>score) {score=value;best=k;}
    }
    if (best<0) return {};
    std::vector<Point> backward, path{base};
    for (int k=best;k!=root;k=parent[k]) backward.push_back(point(k));
    while (!backward.empty()) {
      size_t i=0;
      for (;i<backward.size();++i)
        if (approachClear(path.back(),{path.back(),backward[i]},res,index,free,0.)) break;
      if (i==backward.size()) return {};
      path.push_back(backward[i]);
      backward.resize(i);
    }
    active=true;
    goal=path.back();
    return path;
  }
};
}  // namespace apexnav_planner
