#include <plan_env/isolated_residual.h>
#include <cassert>
#include <array>

using namespace apexnav_planner;
using Cell=ResidualCell;

int main()
{
  std::array<Cell,90> grid;
  grid.fill(Cell::Free);
  auto test=[&](int i){return isolatedResidual(i,10,9,[&](int a){return grid.at(a);});};
  const int a=3*9+4;
  assert(!test(a));
  grid[a]=Cell::Candidate;
  assert(test(a));
  grid[a+10]=Cell::Candidate; // diagonal neighbour counts
  assert(test(a) && test(a+10));
  grid[a+19]=Cell::Candidate;
  assert(test(a) && test(a+19));
  grid[a+29]=Cell::Candidate;
  assert(!test(a) && !test(a+29));
  grid[a+29]=Cell::Protected; // static obstacle, low hit, unknown or unmeasured prior
  assert(!test(a));
  grid[a+29]=Cell::Free;
  grid[a-10]=Cell::Protected;
  assert(!test(a+19));
  grid[9]=Cell::Candidate;
  assert(!test(9) && !test(-1));

  const int64_t t=1000000000LL;
  ResidualHistory h;
  h.hit(t,false);
  assert(!h.transient());
  h={};
  h.hit(t,true);
  h.hit(t+1000000001LL,false);
  assert(!h.transient());
  h={};
  h.hit(t,true);
  h.hit(t+100000000LL,false);
  assert(h.transient());
  for (int i=2;i<6;++i) assert(!h.observe(true,t+i*100000000LL));
  assert(h.observe(true,t+600000000LL));
  assert(!h.observe(false,t+700000000LL));
  assert(!h.observe(true,t+800000000LL));
  assert(!h.observe(true,t+1500000000LL));
  assert(h.observations==1);
  h.hit(t+1600000000LL,false);
  assert(!h.transient() && !h.observations);

  std::array<double,9> depth;
  depth.fill(1.);
  auto clear=[&](bool isolated){
    return backgroundPatch([&](int x,int y){return depth.at(4+x+y*3);},.92,isolated);
  };
  assert(clear(false));
  depth[0]=depth[1]=depth[2]=0.;
  assert(!clear(false) && clear(true));
  depth[7]=0.;
  assert(!clear(true));
  depth.fill(1.);
  depth[4]=0.;
  assert(!clear(true));
  depth[4]=1.;
  depth[6]=.91;
  assert(!clear(true));
}
