#pragma once

#include <exploration_manager/approach_stability.h>
#include <exploration_manager/frontier_recovery.h>
#include <queue>
#include <limits>

namespace apexnav_planner {
namespace physical_approach {

constexpr double front_offset = .21375;  // Tracer Mini, body centre to front edge
constexpr double desired_gap = .50;
constexpr double radius = front_offset + desired_gap;
constexpr double max_heading_error = .21;

struct Range {
  double gap, bearing, error, distance;

  Range(const Eigen::Vector2d& base, double yaw, const Eigen::Vector2d& target) {
    const Eigen::Vector2d d = target-base;
    distance = d.norm();
    gap = (d-front_offset*Eigen::Vector2d(std::cos(yaw),std::sin(yaw))).norm();
    bearing = std::atan2(d.y(),d.x());
    error = std::abs(std::remainder(bearing-yaw,2.*M_PI));
  }
  bool arrived() const {
    return gap >= .40 && gap <= .56 && error <= max_heading_error;
  }
};

// Use the same strict free cells and bent paths as frontier exploration.
// Do not route through the plant or a nearer obstacle to reach a far-side view.
struct ObservationGoal {
  using Point=Eigen::Vector2d;
  using Path=std::vector<Point>;
  Point target;
  const BodyRoute& body;

  bool usable(const Path& path) const {
    if (path.size()<2 || !target.allFinite()) return false;
    const Point end=path.back(), sight=target-end;
    const double distance=sight.norm();
    if (!(distance>=radius-.06) || !body.centerAllowed(body.index(end),false)) return false;
    // The last cells can be occupied by the target itself. Test visibility
    // against real geometry, not the inflated travel cost of that object.
    for (double d=0.;d<distance-.25;d+=body.res*.5)
      if (body.risk(body.index(end+sight*(d/distance)))) return false;
    for (size_t i=1;i<path.size();++i) {
      const Point leg=path[i]-path[i-1];
      if (leg.squaredNorm()<1e-10) continue;
      const double t=std::clamp((target-path[i-1]).dot(leg)/leg.squaredNorm(),0.,1.);
      if ((path[i-1]+t*leg-target).norm()<radius-.06) return false;
    }
    const Point last=end-path[path.size()-2];
    const double yaw=SweptSearch::angle(last), bearing=SweptSearch::angle(sight);
    return last.norm()>1e-5 && body.pivot(end,yaw,bearing);
  }

  Path plan(FrontierRecovery& recovery, SweptSearch& search, Point base, double yaw,
            const InflationQuery& band, const std::function<bool(const Eigen::Vector2i&)>& prior) const {
    const double before=(base-target).norm();
    if (!target.allFinite() || !body.center_free || !std::isfinite(before)) return {};
    return recovery.plan(base,yaw,body.origin,body.res,body.center_free,
        [](const auto&){return false;},band,prior,[&](const Path& p){return usable(p);},
        &search,nullptr,[&](const Point& p,double travel) {
          const double d=(p-target).norm();
          if (d<radius-.06 || d>before-.03) return -std::numeric_limits<double>::infinity();
          // Allow for a few centimetres of tracking tolerance. Prefer a short
          // route among equally close views. Never declare arrival here.
          return -std::abs(d-(radius-.025))-.015*travel;
        });
  }
};

// Local Dijkstra search for a reachable stand-off point, independently of the
// fused cluster's nearest speckle. Only known free cells are allowed.
template<class Free>
std::vector<Eigen::Vector2d> search(const Eigen::Vector2d& base,
    const Eigen::Vector2d& target, const Eigen::Vector2d& origin, double res, Free free,
    const InflationQuery& inflated={}) {
  using Cell = Eigen::Vector2i;
  using Point = Eigen::Vector2d;
  if (!base.allFinite() || !target.allFinite() || !origin.allFinite() ||
      !(res>=.02 && res<=.10)) return {};
  const auto index = [&](const Point& p) -> Cell { return ((p-origin)/res).array().floor().cast<int>(); };
  const auto center = [&](Cell c) -> Point { return origin+res*(c.cast<double>().array()+.5).matrix(); };
  const Cell start=index(base);
  if (!free(start)) return {};
  const int n=static_cast<int>(std::ceil(3.5/res)), width=2*n+1;
  const auto id=[&](Cell d){return (d.x()+n)*width+d.y()+n;};
  const auto cell=[&](int k) -> Cell {return start+Cell(k/width-n,k%width-n);};
  const int first=id(Cell::Zero());
  std::vector<double> cost(width*width, std::numeric_limits<double>::infinity());
  std::vector<int> parent(width*width,-1);
  using Entry = std::pair<double,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
  cost[first]=0.;
  queue.emplace(0.,first);
  double best=std::numeric_limits<double>::infinity();
  int goal=-1;
  while (!queue.empty()) {
    const auto [g,k]=queue.top();
    queue.pop();
    if (g!=cost[k]) continue;
    if (g>=best) break;
    const Cell here=cell(k);
    const double radial=(center(here)-target).norm();
    // Aim just inside the nominal ring to allow for the follower's stop band.
    if (k!=first && radial>=radius-.06 && radial<=radius+.045) {
      const double score=g+2.*std::abs(radial-(radius-.025));
      if (score<best) {best=score; goal=k;}
    }
    for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) {
      if (!x && !y) continue;
      const Cell next=here+Cell(x,y), d=next-start;
      if (d.cwiseAbs().maxCoeff()>n || !free(next)) continue;
      if (x && y && (!free(here+Cell(x,0)) || !free(here+Cell(0,y)))) continue;
      const int j=id(d);
      const double candidate=g+res*cellWeight(inflated,next)*(x && y ? std::sqrt(2.) : 1.);
      if (candidate>=cost[j] || (center(next)-target).norm()<radius-.06) continue;
      cost[j]=candidate;
      parent[j]=k;
      queue.emplace(candidate,j);
    }
  }
  if (goal<0) return {};
  std::vector<Point> backward;
  for (int k=goal;k!=first;k=parent[k]) backward.push_back(center(cell(k)));
  return simplifyGridPath(base,backward,res,index,free,inflated);
}

template<class Free>
std::vector<Eigen::Vector2d> route(const Eigen::Vector2d& base,
    const Eigen::Vector2d& target, const Eigen::Vector2d& origin, double res, Free free,
    const InflationQuery& inflated={}) {
  if (!base.allFinite() || !origin.allFinite() || !(res>=.02 && res<=.10)) return {};
  // Leave extra room for steering about the offset axle. If the base is
  // already close to a boundary, allow it to move out of that margin.
  // The optional inflation penalty applies to both searches.
  const Eigen::Vector2i start=((base-origin)/res).array().floor().cast<int>();
  const int extra=std::lround(.10/res);
  auto preferred=[&](const Eigen::Vector2i& c) {
    if (!free(c)) return false;
    if ((c-start).squaredNorm()*res*res<=.16*.16) return true;
    for (int x=-extra;x<=extra;++x) for (int y=-extra;y<=extra;++y)
      if (!free(c+Eigen::Vector2i(x,y))) return false;
    return true;
  };
  auto path=search(base,target,origin,res,preferred,inflated);
  if (path.empty()) path=search(base,target,origin,res,free,inflated);
  return path;
}
}  // namespace physical_approach
}  // namespace apexnav_planner
