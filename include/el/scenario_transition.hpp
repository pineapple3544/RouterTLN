#pragma once
#include "el/dynamics.hpp"
#include "el/avoid_corridor.hpp"
#include "el/scenario_plan.hpp"

namespace el::scenario {
inline constexpr float transition_steer_rate=1.2f; // rad/s

struct TransitionOptions {
  bool entry=false,exit=false;
  float lateral_accel=5.5f;
};

struct TransitionWindow {
  Mode previous=Mode::Emergency;
  double previous_stamp=-1,until=-1;
  bool previous_exit=false;
  // Return the time since the last driving scan only during a handoff.
  // update 함수는 KN_Yeon 담당 (Git 이력 기준)
  float update(Mode mode,double stamp,bool passing_exit,const TransitionOptions& options,float window=.25f){
    const double elapsed=stamp-previous_stamp;
    if(previous==Mode::Emergency || elapsed<=0 || elapsed>.10)until=-1;
    else if(mode!=previous){
      const bool enabled=mode==Mode::Avoid?options.entry:options.exit;
      until=enabled?stamp+window:-1;
    }else if(mode==Mode::Avoid && previous_exit && !passing_exit){
      until=-1;
    }else if(mode==Mode::Avoid && passing_exit && !previous_exit && options.exit){
      // The tracker can start returning to the line before Race is eligible.
      until=stamp+window;
    }
    previous=mode;
    previous_exit=passing_exit;
    previous_stamp=stamp;
    return stamp<until?static_cast<float>(elapsed):0.f;
  }
};

// Use fresh free-space evidence at the front of the swept corridor. The
// independent braking guard checks the entire body against occupied cells.
// transition_room 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool transition_room(const Memory& memory,const State& pose,double stamp){
  if(!std::isfinite(pose.x)||!std::isfinite(pose.y)||!std::isfinite(pose.yaw))return false;
  if(footprint(memory,pose,.12f)>.5f || gym_front_blocked(memory,pose,.08f))return false;
  const float c=cosf(pose.yaw),s=sinf(pose.yaw);
  for(float offset:{-.20f,0.f,.20f})
    if(memory.scenario_cell(pose.x+.40f*c-offset*s,pose.y+.40f*s+offset*c,stamp)!=Free)
      return false;
  return true;
}

// Predict actuator delay while approaching the current target steering.
// Then require room to brake at the end of this potential join.
// transition_join_clear 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool transition_join_clear(const Memory& memory,DynamicState delayed,Control first,
                                  Control target,double stamp,float remaining){
  DynamicState nominal=delayed;
  Control ramp=first;
  for(int tick=0;tick<35;++tick){
    nominal=physics_step(nominal,target,Vehicle{});
    delayed=physics_step(delayed,ramp,Vehicle{});
    if((tick+1)*.01f>=remaining)ramp=target;
    else if(tick>=2){
      constexpr float increment=.01f*transition_steer_rate;
      ramp.steer+=clamp(target.steer-ramp.steer,-increment,increment);
    }
    if(tick%2==0 && !transition_room(memory,basic(delayed),stamp))return false;
  }
  const State a=basic(delayed),b=basic(nominal);
  if(!(hypotf(a.x-b.x,a.y-b.y)<=.14f && fabsf(wrap(a.yaw-b.yaw))<=.16f))return false;
  State stop=a;
  const Control brake{a.steer,0};
  for(int tick=0;tick<300 && stop.v>.045f;++tick){
    stop=advance(stop,brake,.01f);
    if((tick%2==0 || stop.v<=.045f) && !transition_room(memory,stop,stamp))return false;
  }
  return stop.v<=.045f;
}
}
