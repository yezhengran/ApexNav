#include <exploration_manager/body_route.h>
#include <exploration_manager/frontier_recovery.h>
#include <cassert>
#include <iostream>

using namespace apexnav_planner;
using Eigen::Vector2i;
using Eigen::Vector2d;
int main() {
  Vector2i hit(0,0);
  BodyRoute body{{0,0},.05,[&](const Vector2i& c){return c==hit;}};
  const Vector2d start(0.,0.);
  BodyRoute compact=body;
  compact.body=tracerFootprint(true);
  {
    // An axle-offset pivot crosses an unknown cell. Only a local, uninflated
    // unknown may pass. The same cell remains unusable for a straight leg.
    auto turn=compact;
    hit={70,70};
    const Vector2i gap(0,-1);
    turn.center_free=[&](Vector2i c){return c!=gap;};
    assert(!turn.pivot(start,0.,M_PI/2));
    turn.pivot_unknown=[&](Vector2i c){return c==gap;};
    assert(turn.pivot(start,0.,M_PI/2));
    assert(!turn.centerLine(start,{.025,-.025}));
    turn.pivot_base={1.025,-.025};
    assert(turn.pivot(start,0.,M_PI/2));
    turn.pivot_base.x()+=.001;
    assert(!turn.pivot(start,0.,M_PI/2));
    turn.pivot_base=start;
    hit={1,0};
    assert(!turn.pivot(start,0.,M_PI/2));
    hit={70,70};
    turn.pivot_unknown=[](Vector2i){return false;};
    assert(!turn.pivot(start,0.,M_PI/2));
  }
  assert(compact.body.left==.20 && compact.body.right==.20 && compact.body.allowance==.12);
  for(int y:{6,-7}) {
    hit={18,y}; // Nearest cell edge 30 cm, inside 20 + 12 cm.
    assert(!compact.path(start,0,{start,{1,0}}));
  }
  for(int y:{7,-8}) {
    hit={18,y}; // Nearest cell edge 35 cm.
    assert(compact.path(start,0,{start,{1,0}}));
    assert(!body.path(start,0,{start,{1,0}}));
  }
  hit={18,10}; // 50 cm to the left of the center line, inside 38.5 + 15 cm.
  assert(!body.path(start,0,{start,{1,0}}));
  hit={18,11};
  assert(body.path(start,0,{start,{1,0}}));
  hit={18,-10};
  assert(!body.path(start,0,{start,{1,0}}));
  hit={18,-11};
  assert(body.path(start,0,{start,{1,0}}));
  // Both ends fit, but a rear corner sweeps this cell halfway through the turn.
  bool found=false, compact_found=false;
  for (int x=-14;x<14;++x) for (int y=-14;y<14;++y) {
    hit={x,y};
    Vector2d end(.13,-.13);
    if (body.pivot(start,0,0) && body.pivot(end,M_PI/2,M_PI/2) &&
        !body.pivot(start,0,M_PI/2)) found=true;
    if (compact.pivot(start,0,0) && compact.pivot(end,M_PI/2,M_PI/2) &&
        !compact.pivot(start,0,M_PI/2)) compact_found=true;
  }
  assert(found && compact_found);
  hit={10,22}; // Replay round 027 in world coordinates.
  assert(!body.pivot({.156853,.787142},8.80384,9.1));
  hit={-6,15};
  assert(!body.path({.157416,.787582},8.73834,{{.157416,.787582},{-1.417,2.019}}));
  hit={10,22};
  const auto free=[](Vector2i c){return c.cwiseAbs().maxCoeff()<40;};
  auto unknown=[](Vector2i c){return c==Vector2i(40,0) || c==Vector2i(-40,0);};
  auto allow=[](const std::vector<Vector2d>& p){return p.back().x()<0.;};
  auto p=FrontierRecovery{}.plan({.025,.025},0.,start,.05,free,unknown,{}, {},allow);
  assert(!p.empty() && p.back().x()<0.);
  assert(FrontierRecovery{}.plan({.025,.025},0.,start,.05,free,unknown,{}, {},
      [](const auto&){return false;}).empty());
  std::cout<<"Body route clearance checks passed\n";
}
