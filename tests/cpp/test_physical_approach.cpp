#include <cassert>
#include <plan_env/physical_evidence.h>
#include <exploration_manager/physical_approach.h>

using namespace apexnav_planner;
using Eigen::Vector2d;
using Eigen::Vector2i;
struct Sample { double x,y,z; };

int main() {
  GroundSupport ground;
  std::vector<Sample> floor{{.22,.22,-.04},{.22,.22,.02},{.37,.37,.04},
      {.03,.03,.05},{.12,.12,NAN},{.06,.06,.25},{.06,.06,0.},
      {.32,.32,0.},{.32,.32,-.15},{-.01,.2,0.}};
  ground.update(floor,{0.,0.},.05,10,10,1.18);
  assert(ground.visible==std::vector<int>({44,77}));
  std::reverse(floor.begin(),floor.end());
  ground.update(floor,{0.,0.},.05,10,10,1.18);
  assert(ground.visible==std::vector<int>({44,77}));
  floor.clear();
  ground.update(floor,{0.,0.},.05,10,10,1.18);
  assert(ground.visible.empty());

  std::vector<Sample> low{{.011,.01,.04},{.061,.01,.041},{.111,.01,.20},
      {.161,.01,.201},{.211,.01,.0},{.212,.01,.1},{.263,.01,-.1}};
  for (int order=0;order<2;++order) {
    ground.update(low,{0.,0.},.05,10,10,1.1,true);
    assert(ground.visible==std::vector<int>({0}));
    assert(ground.observed_unknown==std::vector<int>({10,20,40,50}));
    std::reverse(low.begin(),low.end());
  }
  ground.update(floor,{0.,0.},.05,10,10,1.1,true);
  assert(ground.uncertain[20]); // missing depth cannot clear low evidence
  floor.push_back({.11,.01,.02});
  ground.update(floor,{0.,0.},.05,10,10,1.1,true);
  assert(!ground.uncertain[20] && ground.uncertain[40]);

  // A low hit changes planning visibility without suppressing the guard.
  GroundSupport observed;
  for (int order=0;order<2;++order) {
    observed.update(low,{0.,0.},.05,10,10,1.1,true,true);
    assert(observed.visible==std::vector<int>({0}));
    assert(observed.observed_unknown==std::vector<int>({10,20,40,50}));
    assert(!observed.uncertain[0] && !observed.uncertain[30]);
    assert(observed.uncertain[10] && observed.uncertain[20] && observed.uncertain[40]);
    assert(observed.observedLow(10) && observed.observedLow(20) && observed.observedLow(40));
    assert(!observed.observedLow(50) && !observed.observedLow(30));
    std::reverse(low.begin(),low.end());
  }
  // A level-room outlier contributes neither a hazard nor new free space.
  // It must not hide a positive return or suppress a previous low obstacle.
  GroundSupport room;
  std::vector<Sample> mixed{{.011,.01,-.0404},{.012,.01,-.038},
      {.061,.01,-.10},{.111,.01,-.08},{.112,.01,.12},{.161,.01,.35},{.162,.01,-.12}};
  for (int order=0;order<2;++order) {
    room.update(mixed,{0.,0.},.05,10,10,1.1,true,true,true,true,true);
    assert(room.visible==std::vector<int>({0,20}));
    assert(!room.uncertain[0] && !room.uncertain[10] && !room.uncertain[30]);
    assert(room.observedLow(20) && room.raw_high[30]);
    std::reverse(mixed.begin(),mixed.end());
  }
  room.update(std::vector<Sample>{{.111,.01,-.05}},{0.,0.},.05,10,10,1.1,true,true,true,true,true);
  assert(room.visible.empty() && room.observedLow(20));

  // Binary planning evidence survives a shift below the floor estimate.
  // The separate safety layer must still flag that measurement.
  GroundSupport binary;
  for (int order=0;order<2;++order) {
    binary.update(low,{0.,0.},.05,10,10,1.1,true,true,true);
    assert(binary.visible==std::vector<int>({0,10,20,40,50}));
    assert(binary.observed_unknown.empty());
    assert(!binary.uncertain[0] && binary.observedLow(20));
    assert(binary.uncertain[50]==GroundSupport::UNRESOLVED);
    std::reverse(low.begin(),low.end());
  }
  std::vector<Sample> missing{{.111,.01,NAN}};
  binary.update(missing,{0.,0.},.05,10,10,1.1,true,true,true);
  assert(binary.visible.empty() && binary.observed_unknown.empty());
  assert(binary.observedLow(20) && binary.uncertain[50]);
  observed.update(missing,{0.,0.},.05,10,10,1.1,true,true);
  assert(observed.visible.empty() && observed.uncertain[20]);
  observed.update(floor,{0.,0.},.05,10,10,1.1,true,true);
  assert(!observed.uncertain[20] && observed.uncertain[40] && observed.uncertain[50]);

  MeasuredTarget object;
  Vector2d result;
  std::vector<Sample> mask(30,{1.7,0.,.62});
  mask.insert(mask.end(),10,{.05,0.,.3}); // close outliers
  object.observe(mask,1000000000);
  object.observe(mask,1000000000);
  assert(!object.estimate(1100000000,result,true));
  object.observe(mask,1300000000);
  assert(object.estimate(1600000000,result,true));
  assert(result.isApprox(Vector2d(1.7,0.)));
  assert(!object.estimate(3400000000,result,true));
  assert(object.estimate(3400000000,result,false));
  assert(!object.estimate(17000000000LL,result,false));
  object.observe(std::vector<Sample>(30,{.72,0.,.3}),1700000000);
  assert(!object.estimate(1800000000,result,true));

  using namespace physical_approach;
  const Vector2d start(.025,.025), origin(-2.,-2.), goal(1.825,.025);
  assert(!Range(start,0.,goal).arrived()); // even if the legacy endpoint equals start
  assert(!Range(start,.4,start+Vector2d(radius,0.)).arrived());
  assert(!Range(start,0.,start+Vector2d(.5,0.)).arrived());
  assert(Range(start,2.*M_PI,start+Vector2d(radius,0.)).arrived());
  auto index=[&](const Vector2d& p)->Vector2i{return ((p-origin)/.05).array().floor().cast<int>();};
  auto clear=[](Vector2i c){return c.x()!=50 || c.y()>47;};
  const auto path=route(start,goal,origin,.05,clear);
  assert(path.size()>2 && approachClear(start,path,.05,index,clear));
  assert(!approachClear(start,{start,path.back()},.05,index,clear));
  const auto d=goal-path.back();
  assert(Range(path.back(),std::atan2(d.y(),d.x()),goal).arrived());
  assert(route(start,goal,origin,.05,[](Vector2i c){return c.x()!=50;}).empty());
  assert(route(start,goal,origin,.05,[](Vector2i c){return c.x()==c.y();}).empty());
  assert(route(start,goal,origin,.05,[](Vector2i){return false;}).empty());
}
