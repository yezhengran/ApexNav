#include <cassert>
#include <exploration_manager/frontier_progress.h>

using namespace apexnav_planner;
using Point=Eigen::Vector2d;
using Track=FrontierProgress;

int main() {
  const std::vector<Point> route{{0.,0.},{.4,0.},{.4,0.},{.4,.8}};
  Track f;
  const auto clear=[](const auto&){return true;};
  f.start(route,false,0.,0.,0.);
  for (int i=1;i<=20;++i) {
    const Point base(.015*i,0.);
    assert(f.check(base,0.,.5*i,5.,clear)==Track::KEEP);
  }
  assert(f.path==route);
  // Previous route vertices behind the moving base must not block it.
  assert(f.check({.39,.3},1.,11.,5.,[](const auto& suffix) {
    return suffix.size()==3 && (suffix[1]-Point(.4,.3)).norm()<1e-8;
  })==Track::KEEP);
  assert(f.check({.39,.3},1.,11.1,5.,[](const auto&){return false;})==Track::INVALID);
  assert(f.check({.65,.3},1.,11.1,5.,clear)==Track::INVALID);
  assert(f.check({.4,.73},1.,11.1,5.,clear)==Track::REACHED);

  f.start(route,false,0.,0.,10.);
  assert(f.check({0.,0.},0.,14.99,5.,clear)==Track::KEEP);
  assert(f.check({0.,0.},0.,15.,5.,clear)==Track::STALLED);
  // A turn before the first leg counts as progress despite zero translation.
  assert(f.check({0.,0.},.4,15.,5.,clear)==Track::KEEP);
  assert(f.check({0.,0.},.41,20.,5.,clear)==Track::STALLED);
  f.start({},true,2.,-3.,0.);
  assert(f.check({0.,0.},2.75,5.,5.,clear)==Track::KEEP);
  assert(f.check({0.,0.},2.04,6.,5.,clear)==Track::REACHED);
  f.start({},true,-2.,M_PI-.01,0.);
  assert(f.check({0.,0.},-M_PI+.01,5.,5.,clear)==Track::STALLED);
  f.reset();
  assert(!f.active && f.path.empty());
  f.start({Point::Zero()},false,0.,0.,1.);
  assert(!f.active);
}
