#include <exploration_manager/frontier_recovery.h>
#include <cassert>
#include <iostream>

using namespace apexnav_planner;
using Eigen::Vector2d;
using Eigen::Vector2i;
using Path=std::vector<Vector2d>;

int main() {
  const Vector2d base(3.22247843403561,-.725236032769449),goal(2.775,1.02499084472656);
  const double yaw=.5224231333446;
  // Round 030 guide. The first diagonal clips a 9-cell band. Both endpoints
  // are outside and the old 6-cell policy misses this crossing.
  const Vector2i obstacle(265,207);
  const auto outside=[&](Vector2i c){return (c-obstacle).squaredNorm()>81;};
  BodyRoute body{{-10.,-10.},.05,[&](Vector2i c){return c==obstacle;},tracerFootprint(true),outside};
  const Path guide{base,{2.775,.425},goal};
  assert(outside(body.index(base)) && outside(body.index(guide[1])));
  assert(!body.centerLine(base,guide[1]));
  assert(!outside({256,207}) && outside({255,207}));
  SweptSearch search{body};
  auto corrected=search.connect(base,yaw,guide);
  assert(corrected.size()>=3 && corrected.back()==goal && body.path(base,yaw,corrected));
  assert(search.detours==1);
  for (size_t i=1;i<corrected.size();++i) {
    for(int j=0;j<=1000;++j)
      assert(outside(body.index(corrected[i-1]+(corrected[i]-corrected[i-1])*(j*.001))));
  }
  assert(search.connect(base,yaw,{base,{2.825,.375}}).empty());
  // A blocked first leg must change, even before a new map reflects it.
  FrontierRecovery recovery;
  const Vector2d s(.025,.025),e(1.625,.025);
  assert(recovery.retry({s,e},0.,0,true));
  auto retry=recovery.retryPath(search,s,0.);
  assert(recovery.pending.empty() && !recovery.excluded(e));
  assert(retry.size()>=3 && retry.back()==e && body.path(s,0.,retry));
  assert(std::abs(SweptSearch::angle(retry[1]-s))>=.15);
  auto opposite=search.connect(s,0.,{s,e},{0.,1,true});
  assert(!opposite.empty() && opposite[1].y()<s.y());
  // No gap in a full exclusion wall. Reject only after trying alternate bends.
  body.center_free=[](Vector2i c){return c.x()!=215;};
  assert(recovery.retry(retry,0.,0,false));
  assert(recovery.retryPath(search,s,0.).empty() && recovery.excluded(e));
  assert(search.connect(s,0.,{s,e}).empty());
  // Endpoints alone cannot prove a diagonal safe, even at a tangent corner.
  body.center_free=[](Vector2i c){return c!=Vector2i(201,200);};
  assert(!body.centerLine(s,{.075,.075}));
  body.center_free=[](Vector2i){return true;};
  body.risk=[](Vector2i c){return c==Vector2i(215,205);};
  assert(body.centerLine(s,e) && !body.leg(s,0.,e));
  auto bypass=search.connect(s,0.,{s,e});
  assert(!bypass.empty() && bypass.back()==e && body.path(s,0.,bypass));
  std::cout<<"Strict grid and swept route search checks passed\n";
}
