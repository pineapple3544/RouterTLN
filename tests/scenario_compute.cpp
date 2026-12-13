#include "el/scenario_compute.hpp"
#include <cmath>
#include <stdexcept>
using namespace el::scenario;

// check 함수는 KN_Yeon 담당 (Git 이력 기준)
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(){
  ComputeGovernor governor;
  governor.observe(50,25);
  check(governor.level()==ComputeLevel::fixed && governor.allow_smoothing(50,25),"off at startup");
  governor.enable(true);
  governor.observe(10,25);
  check(governor.level()==ComputeLevel::full && !governor.allow_smoothing(20,25),"live smoothing cutoff");
  governor.observe(20,25);
  check(governor.level()==ComputeLevel::reduced,"near deadline");
  governor.observe(25,25);
  check(governor.level()==ComputeLevel::primary_only && !governor.allow_smoothing(1,25),"deadline");
  for(int i=0;i<7;++i)governor.observe(15,25);
  governor.observe(16,25);
  for(int i=0;i<7;++i){governor.enable(true);governor.observe(15,25);}
  check(governor.level()==ComputeLevel::primary_only,"recovery must be consecutive");
  governor.observe(15,25);
  check(governor.level()==ComputeLevel::reduced,"recover one tier");
  for(int i=0;i<8;++i)governor.observe(15,25);
  check(governor.level()==ComputeLevel::full,"full recovery");
  governor.observe(11,10);
  check(governor.level()==ComputeLevel::primary_only,"nondefault deadline");
  governor.enable(false);
  check(governor.allow_smoothing(50,25),"runtime off");
  governor.enable(true);
  check(governor.level()==ComputeLevel::full,"runtime re-enable clears pressure");

  const auto fixed=speculation_limits(ComputeLevel::fixed,1.03,1,.05,55,4);
  const auto full=speculation_limits(ComputeLevel::full,1.03,1,.05,55,4);
  const auto reduced=speculation_limits(ComputeLevel::reduced,1,1,.1,55,4);
  const auto stop=speculation_limits(ComputeLevel::primary_only,1,1,.1,55,4);
  check(std::abs(fixed.until-1.085)<1e-8 && fixed.refinements==24 && fixed.batch==4,"legacy budget");
  check(std::abs(full.until-1.04)<1e-8 && full.batch==4,"queue delay and speed-dependent request interval");
  check(std::abs(reduced.until-1.0275)<1e-8 && reduced.refinements==6 && reduced.batch==1 && reduced.hypothesis_cap==2,"reduced budget");
  check(stop.until==1 && !stop.batch && !stop.refinements,"no optional work");
  check(speculation_limits(ComputeLevel::full,1,1,.1,0,4).until==1,"zero configured budget");
}
