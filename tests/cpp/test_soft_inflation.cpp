#include <cassert>
#include <exploration_manager/frontier_recovery.h>
#include <exploration_manager/physical_approach.h>

using namespace apexnav_planner;
using Eigen::Vector2i;
using Eigen::Vector2d;

int main() {
  const Vector2d base(.025,.025), origin(-2.,-2.), target(2.025,.025);
  auto index=[&](const Vector2d& p)->Vector2i{return ((p-origin)/.05).array().floor().cast<int>();};
  auto free=[](Vector2i c){return c.x()>=40 && c.x()<=76 && std::abs(c.y()-40)<=8;};
  auto unknown=[](Vector2i c){return c.x()==77 && c.y()==40;};
  auto band=[](Vector2i c){return c.x()>=47 && c.x()<=59 && std::abs(c.y()-40)<=2;};
  auto costOf=[&](const std::vector<Vector2d>& route) {
    double sum=0.;
    for (size_t i=1;i<route.size();++i)
      sum+=weightedSegment(route[i-1],route[i],.05,[&](Vector2d p){return band(index(p));});
    return sum;
  };
  auto wall=[](Vector2i c){return c.x()!=50;};
  auto all=[](Vector2i){return true;};
  auto never=[](Vector2i){return false;};

  // A short detour wins even after shortcutting the weighted path.
  auto path=FrontierRecovery{}.plan(base,0.,origin,.05,free,unknown,band);
  assert(path.size()>2 && approachClear(base,path,.05,index,free));
  assert(costOf(path)<costOf({base,path.back()})-.5);
  auto approach=physical_approach::route(base,target,origin,.05,free,band);
  assert(approach.size()>2 && approachClear(base,approach,.05,index,free));
  assert(costOf(approach)<costOf({base,approach.back()})-.5);

  // Inflation may cover the base, the entire passage and the goal.
  FrontierRecovery r;
  path=r.plan(base,0.,origin,.05,free,unknown,all);
  assert(path.size()==2 && approachClear(base,path,.05,index,free));
  assert(std::abs(path.back().x()-1.425)<.01);
  const auto view=path.back();
  auto again=r.plan(base+Vector2d(.15,0.),0.,origin,.05,free,unknown,all);
  assert(again.size()>=2 && (again.back()-view).norm()<1e-6);
  assert(!physical_approach::route(base,target,origin,.05,free,all).empty());
  // Occupied/unknown cells must still disconnect the route.
  assert(FrontierRecovery{}.plan(base,0.,origin,.05,wall,unknown,all).empty());
  assert(physical_approach::route(base,target,origin,.05,wall,all).empty());
  assert(FrontierRecovery{}.plan(base,0.,origin,.05,never,unknown,all).empty());

  std::vector<Vector2d> short_path{base,base+Vector2d(.25,0.)};
  assert(!trimFrontierView(short_path,short_path.back()) && short_path.empty());
  auto cost=[](const Vector2d& p){return p.x()>=.25 && p.x()<.75;};
  assert(std::abs(weightedSegment({0.,0.},{1.,0.},.05,cost)-2.)<1e-8);
}
