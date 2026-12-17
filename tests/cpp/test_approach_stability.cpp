#include <exploration_manager/approach_stability.h>
#include <cassert>
#include <limits>

using namespace apexnav_planner;
using Eigen::Vector2d;
using Path = std::vector<Vector2d>;

int main()
{
  const Path original{{0., 0.}, {.4, .1}, {4.08,.52}};
  const Path similar{{.01, 0.}, {.4, -.1}, {4.1,.51}};
  const Path frontier{{.03,.01}, {.6,-.5}};
  auto clear = [](const Path&) { return true; };
  auto blocked = [](const Path&) { return false; };
  using S = ApproachStability;
  S s;
  // An unrelated frontier must not steer the robot for a one-cycle loss.
  assert(s.select(1,false,original,0.,clear) == S::ACCEPT);
  assert(s.select(-1,true,frontier,.5,clear) == S::KEEP);
  assert(s.select(1,false,similar,1.,clear) == S::KEEP);
  assert(s.path == original);
  assert(s.select(1,false,similar,1.5,clear) == S::ACCEPT);
  assert(s.path == similar);
  // A blocked cached path cannot be revived by a later clear grid.
  assert(s.select(-1,true,frontier,2.,blocked) == S::WAIT);
  assert(s.path.empty());
  assert(s.select(-1,true,frontier,2.5,clear) == S::WAIT);
  assert(s.select(-1,true,frontier,3.,clear) == S::ACCEPT);
  assert(s.target < 0);
  // A real target change, moved goal, expired cache or replan takes precedence.
  assert(s.select(1,false,original,4.,clear) == S::ACCEPT);
  assert(s.select(2,false,similar,4.5,clear) == S::ACCEPT);
  assert(s.select(2,false,frontier,5.,clear) == S::ACCEPT);
  assert(s.select(-1,true,original,7.,clear) == S::ACCEPT);
  assert(s.select(1,false,original,8.,clear) == S::ACCEPT);
  assert(s.select(1,false,similar,8.5,blocked) == S::ACCEPT);
  s.reset();
  assert(s.select(-1,true,frontier,9.,clear) == S::ACCEPT);

  const Vector2d start(.025,.025);
  auto index = [](const Vector2d& p) -> Eigen::Vector2i {
    return (p/.05).array().floor().cast<int>();
  };
  auto free = [](const Eigen::Vector2i&) { return true; };
  auto forbidden = [](const Eigen::Vector2i& c) { return c != Eigen::Vector2i(2,1); };
  assert(approachClear(start,original,.05,index,free));
  assert(!approachClear(start,Path{start,{.525,.525}},.05,index,forbidden));
  assert(!approachClear(start,Path{start,{.03,.04}},.05,index,free));
  assert(!approachClear({.5,.5},original,.05,index,free));
  assert(!approachClear(start,Path{start,{std::numeric_limits<double>::quiet_NaN(),0}},.05,index,free));
  assert(!approachClear(start,Path{start,{.525,.025}},.05,index,
    [](const Eigen::Vector2i& c){return c.x()!=6;}));
}
