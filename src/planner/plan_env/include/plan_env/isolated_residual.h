#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

namespace apexnav_planner {

// The input is the uninflated, unsuppressed grid. Diagonal contacts count.
// Every exterior neighbour must be measured free, including at the map edge.
enum class ResidualCell { Free, Candidate, Protected };

template<class Classify>
bool isolatedResidual(int seed, int nx, int ny, Classify classify)
{
  if (seed<0 || nx<=0 || ny<=0 || seed>=nx*ny ||
      classify(seed)!=ResidualCell::Candidate) return false;
  std::array<int,3> group{seed};
  int size=1;
  for (int i=0;i<size;++i) {
    const int x=group[i]/ny, y=group[i]%ny;
    if (x==0 || y==0 || x==nx-1 || y==ny-1) return false;
    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) {
      const int a=group[i]+dx*ny+dy;
      if (std::find(group.begin(),group.begin()+size,a)!=group.begin()+size) continue;
      const auto state=classify(a);
      if (state==ResidualCell::Protected) return false;
      if (state==ResidualCell::Candidate) {
        if (size==3) return false;
        group[size++]=a;
      }
    }
  }
  return true;
}

struct ResidualHistory {
  bool was_free=false;
  int64_t first_hit=0, last_hit=0, since=0, last=0;
  int observations=0;

  void hit(int64_t stamp, bool free_before) {
    if (!first_hit) { first_hit=stamp; was_free=free_before; }
    last_hit=stamp;
    since=last=observations=0;
  }
  bool transient() const {
    return first_hit && was_free && last_hit-first_hit<=1000000000LL;
  }
  bool observe(bool isolated, int64_t stamp) {
    if (!isolated || !transient() || stamp<=last_hit || stamp<=last) {
      since=last=observations=0;
      return false;
    }
    if (!last || stamp-last>500000000LL) { since=stamp; observations=0; }
    last=stamp;
    return ++observations>=5 && stamp-since>=400000000LL;
  }
};

// Only missing peripheral pixels may be tolerated on a transient island.
// The centre ray must see past the old hit and no valid ray may contradict it.
template<class Depth>
bool backgroundPatch(Depth depth, double minimum, bool isolated)
{
  int valid=0;
  for (int v=-1;v<=1;++v) for (int u=-1;u<=1;++u) {
    const double d=depth(u,v);
    if (d==0. && isolated && (u || v)) continue;
    if (!(d>=minimum)) return false;
    ++valid;
  }
  return valid>=6;
}

}  // namespace apexnav_planner
