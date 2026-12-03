#pragma once
#include "el/avoid_corridor.hpp"
#include "el/tracker_speed.hpp"

namespace el::scenario {
inline bool recently_free(const Memory& m,float x,float y,double stamp){
  if(m.scenario_cell(x,y,stamp)==Occupied)return false;
  // Sparse lidar rays can leave a one-cell sampling gap; a nearby ray is evidence,
  // not proof. Retain a conservative stopping envelope and the independent guard.
  if(m.scenario_cell(x,y,stamp)==Free)return true;
  for(float dx:{-.04f,0.f,.04f})for(float dy:{-.04f,0.f,.04f})
    if(m.scenario_cell(x+dx,y+dy,stamp)==Free)return true;
  return false;
}
inline bool observed_front(const Memory& map,float x,float y,float yaw,double stamp){
  const float c=cosf(yaw),s=sinf(yaw);
  for(float d:{-.10f,0.f,.10f})
    if(!recently_free(map,x+.29f*c-d*s,y+.29f*s+d*c,stamp))return false;
  return true;
}
// A trajectory can clear the next box while its stopping arc clips the
// inside of the turn. Test the held-wheel braking arc at future rollout poses.
inline bool stopping_arc_clear(const Memory& memory,State pose,bool fast){
  const Control braking{pose.steer,0};
  // At 5.5 m/s the kinematic brake takes longer than one second to settle.
  // Match the final guard's fail-closed ceiling and exit as soon as stopped.
  const int max_ticks=fast?300:100;
  for(int i=0;pose.v>.045f && i<max_ticks;++i){
    pose=advance(pose,braking,.01f);
    if(i%3!=2 && pose.v>.045f && !(fast && pose.v>previous_cruise_cap))continue;
    if(footprint(memory,pose,.075f)>.5f || gym_front_blocked(memory,pose,.035f))return false;
  }
  return pose.v<=.045f;
}

struct RaceLine {bool clear;float speed;};
inline RaceLine inspect_race_line(const Frame& frame,const Memory& m,double stamp,
                                  float approach_cap,float next_v,bool fast){
  const float v=fmaxf(0.f,frame.car.v);
  bool race_clear=fabsf(frame.offset)<.14f&&fabsf(wrap(frame.car.yaw-frame.ref[0].yaw))<.18f;
  const float stop=stopping_distance(fmaxf(v,next_v),frame.brake);
  const float handoff=fmaxf(2.2f+.65f*v,stop);
  // Inspect the whole cruise frame for acceleration and downstream curves.
  // A distant obstruction caps Race speed; Avoid takes over when it is in reach.
  const float horizon=fast?(points-1)*frame.spacing:
    std::min(5.5f,1.5f+.25f*v+v*v/(2*frame.brake))+.5f;
  float race_visible=0,curve_cap=frame.cap;bool visibility_open=true;
  for(int i=0;i<points && i*frame.spacing<=horizon;++i){
    const float along=i*frame.spacing;
    const auto& r=frame.ref[i];State s{r.x,r.y,r.yaw,fast?v:0.f};
    if(footprint(m,s,.11f)>.5f || gym_front_blocked(m,s,.06f)){
      if(!fast || along<=handoff)race_clear=false;
      break;
    }
    if(i<points-1){
      const float k=wrap(frame.ref[i+1].yaw-r.yaw)/frame.spacing;
      const float local=sqrtf(frame.lateral_accel/fmaxf(.01f,fabsf(k)));
      curve_cap=fminf(curve_cap,sqrtf(local*local+2*frame.brake*fmaxf(0.f,i*frame.spacing-.20f*frame.car.v)));
    }
    if(frame.spacing>station_step && i>0){
      const auto& prev=frame.ref[i-1];
      State mid{.5f*(r.x+prev.x),.5f*(r.y+prev.y),prev.yaw+.5f*wrap(r.yaw-prev.yaw),v};
      if(footprint(m,mid,.11f)>.5f || gym_front_blocked(m,mid,.06f)){
        if(along-.5f*frame.spacing<=handoff)race_clear=false;
        break;
      }
      if(visibility_open)visibility_open=observed_front(m,mid.x,mid.y,mid.yaw,stamp);
    }
    if((fast || i>=2) && visibility_open){
      visibility_open=observed_front(m,r.x,r.y,r.yaw,stamp);
      if(visibility_open)race_visible=i*frame.spacing;
    }
  }
  const float speed_cap=std::min({curve_cap,approach_cap,braking_cap(race_visible,frame.brake)});
  if(fast && race_visible<stop)race_clear=false;
  return {race_clear,speed_cap};
}
}
