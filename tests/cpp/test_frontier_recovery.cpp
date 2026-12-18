#include <cassert>
#include <exploration_manager/frontier_recovery.h>

using namespace apexnav_planner;
using Eigen::Vector2i;
using Eigen::Vector2d;

int main() {
  FrontierRecovery r;
  Vector2d start(.025,.025), origin(-10.,-10.);
  auto index=[](Vector2d p)->Vector2i{return ((p.array()+10.)/.05).floor().cast<int>();};
  auto free=[](Vector2i c){
    return c.y()>=189 && c.y()<=211 && c.x()>=126 && c.x()<=270 &&
        !(c.y()<205 && c.x()==234);
  };
  auto unknown=[](Vector2i c){return (c.x()==271 || c.x()==125) && c.y()==200;};
  auto a=r.plan(start,0.,origin,.05,free,unknown);
  assert(!a.empty() && a.back().x()>3. && approachClear(start,a,.05,index,free));
  assert(!approachClear(start,{start,a.back()},.05,index,free));
  r.reject(a.back());
  auto b=r.plan(start,0.,origin,.05,free,unknown);
  assert(!b.empty() && b.back().x()<-3. && approachClear(start,b,.05,index,free));
  r.reject(b.back());
  assert(r.plan(start,0.,origin,.05,free,unknown).empty());
  assert(FrontierRecovery{}.plan(start,0.,origin,.05,[](Vector2i){return false;},unknown).empty());
  assert(FrontierRecovery{}.plan(start,0.,origin,.05,free,[](Vector2i){return false;}).empty());
}
