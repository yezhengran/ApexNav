#include <cassert>
#include <exploration_manager/frontier_recovery.h>
#include <exploration_manager/physical_approach.h>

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
  // A visited-only strip is traversable but cannot produce a frontier
  // at its outer edge. Keep the opposite, measured opening available.
  auto inferred=[](Vector2i c){return c.x()>=270 || c.x()==199;};
  auto other=FrontierRecovery{}.plan(start,0.,origin,.05,free,unknown,{},inferred);
  assert(!other.empty() && other.back().x() < -3.);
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

  // Two openings, with the plant outside the grid on the far side. The
  // shorter route is on the wrong side. Keep all body and inflation vetoes.
  const auto hallway=[](Vector2i c) {
    return c.x()>=178 && c.x()<=250 && c.y()>=187 && c.y()<=213;
  };
  const auto exits=[](Vector2i c){return (c.x()==177 || c.x()==251) && c.y()==200;};
  const auto no_band=[](Vector2i){return false;};
  BodyRoute body{origin,.05,[](Vector2i){return false;},tracerFootprint(true),hallway};
  SweptSearch search{body};
  const Vector2d far(4.6,.025);
  auto nearest=FrontierRecovery{}.plan(start,0.,origin,.05,hallway,exits,no_band,{}, {},&search);
  auto guided=FrontierRecovery{}.plan(start,0.,origin,.05,hallway,exits,no_band,{}, {},&search,&far);
  assert(nearest.size()>1 && nearest.back().x()<0.);
  assert(guided.size()>1 && guided.back().x()>2. && guided.back().x()<2.2);
  assert((guided.back()-far).norm()<(start-far).norm()-.2 && body.path(start,0.,guided));
  auto closed=[](Vector2i c){return c.x()==216;};
  auto outside=[&](Vector2i c){return hallway(c) && !closed(c);};
  body.center_free=outside;
  assert(FrontierRecovery{}.plan(start,0.,origin,.05,outside,exits,closed,{}, {},&search,&far).empty());
  assert(!FrontierRecovery{}.plan(start,0.,origin,.05,outside,exits,closed,{}, {},&search).empty());

  // The nearer opening requires a right pivot. A right obstruction must
  // select the other opening, even if that route scores lower.
  auto room=[](Vector2i c) {
    return c.x()>=190 && c.x()<=210 && c.y()>=179 && c.y()<=235;
  };
  auto edges=[](Vector2i c){return c.x()==200 && (c.y()==178 || c.y()==236);};
  auto south=[](Vector2i c){return c.x()==200 && c.y()==178;};
  auto band=[](Vector2i){return false;};
  for (int blocked : {-1,1}) {
    FrontierRecovery f;
    f.reject(Vector2d(1.,0.),blocked);
    auto p=f.plan(start,2*M_PI,origin,.05,room,edges,band);
    assert(p.size()>=2 && (p[1]-start).y()*blocked<0);
    assert(approachClear(start,p,.05,index,room));
  }
  FrontierRecovery f;
  f.reject(Vector2d(1.,0.),-1);
  assert(f.plan(start,0.,origin,.05,room,south,band).empty());
  f.reject(Vector2d(1.,0.));
  assert(f.preferred_turn==0 && f.plan(start,0.,origin,.05,room,south,band).size()>=2);

  // Interior views need no adjacent unknown. Reserve the stand-off, skip
  // inferred-only destinations, and recompute alternatives when obstructed.
  const Vector2d plant(1.825,.025);
  auto view_free=[](Vector2i c){return c.x()>=195 && c.x()<231 && c.y()>=185 && c.y()<216;};
  BodyRoute floor{origin,.05,[](Vector2i){return false;},tracerFootprint(true),view_free};
  physical_approach::ObservationGoal view{plant,floor};
  SweptSearch check{floor};
  FrontierRecovery rec;
  auto chosen=view.plan(rec,check,start,0.,band,{});
  assert(chosen.size()>=2 && floor.path(start,0.,chosen));
  assert(std::abs((chosen.back()-plant).norm()-physical_approach::radius)<.05);
  assert(view.usable(chosen));
  // Do not choose a pose behind the plant by cutting through it.
  assert(!view.usable({start,{2.625,.025}}));
  auto prior=[](Vector2i c){return c.x()>=217;};
  auto farther=view.plan(rec,check,start,0.,band,prior);
  assert(farther.size()>=2 && farther.back().x()<.85 && view.usable(farther));
  assert(!prior(floor.index(farther.back())));
  rec.reject(chosen.back());
  auto alternate=view.plan(rec,check,start,0.,band,{});
  assert(!alternate.empty() && !rec.excluded(alternate.back()));
  floor.risk=[](Vector2i c){return c.x()==227;};
  assert(!view.usable(chosen));
  FrontierRecovery blocked;
  assert(view.plan(blocked,check,start,0.,band,{}).empty());
}
