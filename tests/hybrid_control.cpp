#include "el/scenario_driver.hpp"
#include "el/section_router.hpp"
#include <stdexcept>
#include <string>

using namespace el;

// require 함수는 KN_Yeon 담당 (Git 이력 기준)
static void require(bool condition,const char* message){
  if(!condition)throw std::runtime_error(message);
}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  if(argc!=3)throw std::invalid_argument("expected Berlin map and control residual weights");
  scenario::Action action;
  scenario::Residual net(argv[2]);
  scenario::Features features{};
  action.base={0,2.f};
  action.set_tracking_command(net.infer(features),5.5f);
  require(std::abs(action.correction.steer)<=.08f && std::abs(action.correction.speed)<=.5f,
          "Berlin residual exceeded trained control bounds");
  action.set_tracking_command({.08f,.5f},5.5f);
  require(action.command.speed==2.f,"residual exceeded geometric speed cap");
  action.base={.39f,3.5f};
  action.set_tracking_command({.08f,.5f},5.5f);
  require(action.command.steer==.4f && action.command.speed<2.1f,"steering or corner speed cap");
  action.base={0,.2f};
  action.set_tracking_command({0,-.5f},5.5f);
  require(action.command.speed==0,"negative corrected speed");

  // Berlin pose with an open straight braking envelope and a wall on the
  // longer preview of the positively corrected steering command.
  Memory map(argv[1]);
  State car{6.008578777f,-11.02988911f,-1.717674375f,3.5f,0,0};
  Control base{0,3.5f},corrected{.08f,3.5f};
  auto decide=[&](Control proposal,const Control* fallback,bool valid=true){
    SectionRouter router;
    return router.guard_external(map,car,proposal,4.6f,.025f,valid,"proposal",Mode::Avoid,fallback);
  };
  auto accepted=decide(base,&corrected);
  require(std::string(accepted.reason)=="proposal","valid primary should win");
  auto fallback=decide(corrected,&base);
  require(std::string(fallback.reason)=="scenario_tracker_fallback" && fallback.mode==Mode::Avoid &&
          fallback.command.steer==base.steer && fallback.command.speed==base.speed,
          "unsafe correction should revert to the verified tracker");
  auto legacy=decide(corrected,nullptr);
  Control unsafe{.16f,3.5f};
  auto rejected=decide(corrected,&unsafe);
  require(std::string(legacy.reason)==rejected.reason && legacy.command.steer==rejected.command.steer &&
          legacy.command.speed==rejected.command.speed,"unverified tracker bypassed the guard");
  require(decide(corrected,&base,false).command.speed==0,"missing plan produced motion");
  // At this bend even half speed fails the braking preview. A slower arc
  // fits the known wall and still requires a valid geometric plan.
  State bend{-1.275f,-4.325f,2.55f,.55f,.25f,0};
  auto bend_command=[&](bool allow_low_speed,bool valid){
    SectionRouter router;
    return router.guard_external(map,bend,{.28f,2.f},4.6f,.025f,valid,"tracker",
                                 Mode::Avoid,nullptr,allow_low_speed);
  };
  require(bend_command(false,true).command.speed==0,"expected ordinary preview to brake");
  auto slow=bend_command(true,true);
  require(std::string(slow.reason)=="scenario_verified_low_speed" &&
          slow.command.speed>0 && slow.command.speed<1.f,"safe low-speed trajectory missing");
  require(bend_command(true,false).command.speed==0,"low-speed check requires a valid plan");
}
