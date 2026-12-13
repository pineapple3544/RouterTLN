#include "el/section_router.hpp"
#include <stdexcept>
#include <string>

using namespace el;
// check 함수는 KN_Yeon 담당 (Git 이력 기준)
static void check(bool ok,const char* message){
  if(!ok)throw std::runtime_error(message);
}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  if(argc!=2)throw std::invalid_argument("expected Berlin map");
  Memory map(argv[1]);
  const State car{6.008578777f,-11.02988911f,-1.717674375f,1.6f,0,0};
  Scan scan;scan.pose=car;scan.stamp=1.;scan.valid.fill(1);scan.ranges.fill(scan.range_max);
  const scenario::TransitionOptions both{true,true,5.5f},off{};
  auto tick=[&](SectionRouter& r,Mode mode,Control target,double stamp,
                scenario::TransitionOptions options,bool exit=false,bool valid=true){
    return r.guard_external(map,car,target,4.6f,.025f,valid,"nominal",mode,nullptr,
                            mode==Mode::Avoid,options,stamp,exit);
  };
  auto handoff=[&](Mode from,Mode to,scenario::TransitionOptions options,bool exit=false){
    SectionRouter r;
    auto first=tick(r,from,{0,1.6f},1.,options);
    check(!first.transition_tested,"unexpected handoff on startup");
    return tick(r,to,{.24f,1.6f},1.025,options,exit);
  };
  auto same_as_baseline=[&](Mode from,Mode to){
    const auto base=handoff(from,to,off),gated=handoff(from,to,both);
    check(gated.transition_tested && !gated.transition_smoothed,"expected rejected candidate");
    check(base.mode==gated.mode && base.command.steer==gated.command.steer &&
          base.command.speed==gated.command.speed && std::string(base.reason)==gated.reason,
          "rejection must preserve the guarded baseline");
  };
  same_as_baseline(Mode::Race,Mode::Avoid); // Unknown corridor.
  map.update(scan);
  for(Mode from:{Mode::Race,Mode::Avoid}){
    Mode to=from==Mode::Race?Mode::Avoid:Mode::Race;
    auto d=handoff(from,to,both);
    check(d.transition_smoothed && d.mode==to && fabsf(d.command.steer-.03f)<1.e-5f &&
          d.command.speed==1.6f,"open handoff should ramp immediately under destination authority");
    scenario::TransitionOptions other{from==Mode::Avoid,from==Mode::Race,5.5f};
    check(!handoff(from,to,other).transition_tested,"disabled direction used smoothing");
  }
  check(!handoff(Mode::Avoid,Mode::Avoid,both).transition_tested,"ordinary Avoid tracking");
  check(handoff(Mode::Avoid,Mode::Avoid,both,true).transition_smoothed,"return starts under Avoid");

  SectionRouter r;
  tick(r,Mode::Race,{0,1.6f},1.,both);
  check(!tick(r,Mode::Avoid,{.24f,1.6f},1.12,both).transition_tested,"stale transition");
  auto wait=tick(r,Mode::Race,{.24f,1.6f},1.145,both,false,false);
  check(!wait.transition_tested && wait.command.speed==0,"no-plan stop");
  check(!tick(r,Mode::Avoid,{0,1.6f},1.17,both).transition_tested,"old mode after stop");
  r.record_withheld_command(car);
  check(!tick(r,Mode::Race,{0,1.6f},1.195,both).transition_tested,"old mode after withheld command");

  scenario::TransitionWindow window;
  window.update(Mode::Race,1,false,both);
  for(int n=1;n<=12;++n){
    const float dt=window.update(Mode::Avoid,1+.025*n,false,both);
    check((dt>0)==(n<=10),"handoff window expiry");
  }
  window={};
  window.update(Mode::Avoid,1,false,both);
  check(window.update(Mode::Avoid,1.025,true,both)>0,"observed pass should arm exit");
  check(window.update(Mode::Avoid,1.050,false,both)==0,"new hazard cancels early return");
  // Close return on the right of the front footprint. The original sharper
  // turn still passes its ordinary guard, but the extra transition reserve fails.
  scan.ranges[69]=.45f;
  map.update(scan);
  same_as_baseline(Mode::Race,Mode::Avoid);
  same_as_baseline(Mode::Avoid,Mode::Race);
  check(handoff(Mode::Race,Mode::Avoid,both).command.steer==.24f,"tight passage needs nominal steer");
}
