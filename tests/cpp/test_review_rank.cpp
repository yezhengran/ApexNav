#include <plan_env/review_rank.h>
#include <cassert>
#include <limits>
#include <initializer_list>
using apexnav_planner::reviewRank;
int main() {
  using apexnav_planner::stepBudgetFallback;
  for (int step : {0, 399, 400, 500, 1000000}) {
    assert(!stepBudgetFallback(true, step >= 400));
    assert(stepBudgetFallback(false, step >= 400) == (step >= 400));
  }
  // Late unconfirmed ranking reverses fusion-only order.
  assert(reviewRank(.8,true,true,2,true,.1) < reviewRank(.6,true,true,2,true,.9));
  assert(reviewRank(.8,true,false,2,true,.1) == .8);
  assert(reviewRank(.8,false,true,2,true,.1) == .8);
  assert(reviewRank(.8,true,true,0,false,0) == .8);
  assert(reviewRank(.8,true,true,1,true,.1) == .8);
  assert(reviewRank(.8,true,true,3,true,.1) == .8);
  assert(reviewRank(.8,true,true,2,true,0) == .4);
  bool caught=false;try {reviewRank(.8,true,true,2,true,std::numeric_limits<double>::quiet_NaN());} catch (...) {caught=true;}
  assert(caught);
  using apexnav_planner::validReviewReceipt;
  assert(validReviewReceipt(true,4,5,42,42,10,10,2,.5));
  assert(!validReviewReceipt(true,4,5,41,42,10,10,2,.5));
  assert(!validReviewReceipt(true,4,5,42,42,9,10,2,.5));
  assert(!validReviewReceipt(true,4,6,42,42,10,10,2,.5));
  assert(!validReviewReceipt(true,-1,0,42,42,10,10,2,.5));
  assert(!validReviewReceipt(false,4,5,42,42,10,10,2,.5));
  assert(!validReviewReceipt(true,4,5,42,42,10,10,0,.5));
  assert(!validReviewReceipt(true,4,5,42,42,10,10,2,1.1));
  using apexnav_planner::annularCandidateBefore;
  assert(annularCandidateBefore(0,.1,2,true,.9,1,.9,2,true,.1,true));
  assert(!annularCandidateBefore(0,.1,2,true,.9,1,.9,2,true,.1,false));
  assert(annularCandidateBefore(0,.1,2,true,0.,1,1.,0,false,0.,true));
  assert(annularCandidateBefore(0,.1,1,true,.6,1,.9,2,true,.9,true));
  assert(annularCandidateBefore(0,.1,2,true,.6,1,.9,2,true,.6,true));
  // Ordering changes no stored fusion or Qwen values and does not confirm uncertainty.
}
