#pragma once
#include "el/avoid_corridor.hpp"
#include "el/tracker_speed.hpp"
#include "el/pair_passage.hpp"

namespace el::scenario {
// recently_free 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool recently_free(const Memory& m,float x,float y,double stamp){
  if(m.scenario_cell(x,y,stamp)==Occupied)return false;
  // Sparse lidar rays can leave a one-cell sampling gap; a nearby ray is evidence,
  // not proof. Retain a conservative stopping envelope and the independent guard.
  if(m.scenario_cell(x,y,stamp)==Free)return true;
  for(float dx:{-.04f,0.f,.04f})for(float dy:{-.04f,0.f,.04f})
    if(m.scenario_cell(x+dx,y+dy,stamp)==Free)return true;
  return false;
}
// observed_front 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool observed_front(const Memory& map,float x,float y,float yaw,double stamp){
  const float c=cosf(yaw),s=sinf(yaw);
  for(float d:{-.10f,0.f,.10f})
    if(!recently_free(map,x+.29f*c-d*s,y+.29f*s+d*c,stamp))return false;
  return true;
}
// Once the planner has connected the passage, allow speed supported by the
// continuously observed, buffered length of that particular path.
// verified_passage_cap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float verified_passage_cap(const Path& path,int near,const Memory& memory,float visible,
                                  float entry_cap,float path_cap,float brake,double stamp){
  if(path_cap<=entry_cap || braking_cap(visible,brake)<=entry_cap)return entry_cap;
  const float required=stopping_distance(path_cap,brake);
  float clear=0;
  for(int i=near;i<points-1;++i){
    const auto& a=path.p[i];const auto& b=path.p[i+1];
    const float ds=b.s-a.s;
    const int samples=std::max(1,int(ceilf(ds/station_step)));
    for(int j=(i==near?0:1);j<=samples;++j){
      const float t=float(j)/samples;
      const float station=a.s+t*ds-path.p[near].s;
      const State pose{a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.yaw+t*wrap(b.yaw-a.yaw)};
      if(station>visible || !observed_front(memory,pose.x,pose.y,pose.yaw,stamp) ||
         footprint(memory,pose,.18f)>.5f || gym_front_blocked(memory,pose,.10f))
        return fmaxf(entry_cap,braking_cap(clear,brake));
      clear=station;
      if(clear>=required)return path_cap;
    }
  }
  return fmaxf(entry_cap,braking_cap(clear,brake));
}
// A trajectory can clear the next box while its stopping arc clips the
// inside of the turn. Test the held-wheel braking arc at future rollout poses.
// stopping_arc_clear 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool stopping_arc_clear(const Memory& memory,State pose){
  const Control braking{pose.steer,0};
  // At 5.5 m/s the kinematic brake takes longer than one second to settle.
  // Match the final guard's fail-closed ceiling and exit as soon as stopped.
  const int max_ticks=300;
  float since_check=0;
  for(int i=0;pose.v>.045f && i<max_ticks;++i){
    pose=advance(pose,braking,.01f);
    since_check+=.01f*pose.v;
    if(since_check<.035f && pose.v>.045f)continue;
    since_check=0;
    if(footprint(memory,pose,.075f)>.5f || gym_front_blocked(memory,pose,.035f))return false;
  }
  return pose.v<=.045f;
}

// A sharp turn well beyond the next stop need not constrain the current
// command. Follow the delayed wheel for the actual stopping distance.
// Every stop and the final independent command guard must still fit.
// passage_preview 함수는 KN_Yeon 담당 (Git 이력 기준)
template<class Steering>
inline bool passage_preview(const Path& path,int near,const State& car,float slip,Control previous,
                            const Memory& map,double stamp,float visible,float speed,float brake,
                            Steering steering){
  if(near<0 || near>=points-1 || !(speed>0 && brake>0) || car.v<.65f)return false;
  const float reach=stopping_distance(fmaxf(speed,car.v),fminf(brake,6.f))+.10f;
  if(visible<reach || path.p[points-1].s-path.p[near].s<reach)return false;
  DynamicState dyn{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},
                   {previous.steer,previous.steer}};
  float distance=0;
  int j=near;
  Control u{};
  for(int tick=0;tick<140;++tick){
    const State pose=basic(dyn);
    if(!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw))return false;
    while(j<points-1){
      const auto& a=path.p[j];const auto& b=path.p[j+1];
      if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
      ++j;
    }
    const auto& ref=path.p[j];
    if(hypotf(pose.x-ref.x,pose.y-ref.y)>.19f || fabsf(wrap(pose.yaw-ref.yaw))>.32f)return false;
    if(tick%2==0 || distance>=reach){
      if(footprint(map,pose,.10f)>.5f || gym_front_blocked(map,pose,.065f) ||
         !observed_front(map,pose.x,pose.y,pose.yaw,stamp))return false;
      if((tick%10==0 || distance>=reach) && !stopping_arc_clear(map,pose))return false;
    }
    if(distance>=reach)return true;
    if(j==points-1)return false;
    if(tick%3==0){
      u={steering(path,j,pose),std::min({speed,ref.speed,path.p[std::min(points-1,j+2)].speed})};
      if((speed>2.65f && fabsf(u.steer)>.38f) || u.speed<1.4f)return false;
    }
    dyn=physics_step(dyn,u,Vehicle{});distance+=.01f*pose.v;
  }
  return false;
}

// After the near gate falls behind the axle, the steering may still
// point away from the exit. Reserve the metre used by align_bend_exit
// and enough time to reverse the wheel before the heading error grows.
// exit_alignment_cap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float exit_alignment_cap(const Frame& frame,float speed){
  if(!(frame.spacing>0) || fabsf(frame.offset)<=.28f)return frame.cap;
  const float side=copysignf(1.f,frame.offset);
  const float wheel=side*frame.car.steer;
  if(wheel>.08f || side*wrap(frame.ref[0].yaw-frame.car.yaw)<-.10f)return frame.cap;
  for(int j=1;j<points && j*frame.spacing<=2.5f;++j){
    if(side*wrap(frame.ref[j].yaw-frame.car.yaw)<.80f ||
       side*wrap(frame.ref[j].yaw-frame.ref[0].yaw)<.55f)continue;
    const float delay=fmaxf(brake_delay,.04f+(.28f-wheel)/3.2f);
    const float room=fmaxf(0.f,j*frame.spacing-1.f-delay*speed);
    return fminf(frame.cap,sqrtf(2.65f*2.65f+2.f*frame.brake*room));
  }
  return frame.cap;
}

// Keep an independent entry bound for turns that a straight pass
// preview cannot validate. The longer approach bound can be raised
// once there is enough verified free space along the connected path.
struct BendCaps {float approach,entry;};
// bend_caps 함수는 KN_Yeon 담당 (Git 이력 기준)
inline BendCaps bend_caps(const Frame& frame,int center,float speed,float limit){
  const float diameter=2.f*.3302f/tanf(.38f);
  const float brake_room=fmaxf(0.f,center*frame.spacing-diameter-brake_delay*speed);
  const float approach=sqrtf(limit*limit+2.f*frame.brake*brake_room);
  const int exit=std::min(points-1,center+int(ceilf(1.5f/frame.spacing)));
  const float turn=wrap(frame.ref[exit].yaw-frame.ref[center].yaw);
  if(fabsf(turn)>.78f && limit<2.5f)return {approach,approach};
  // A wide first gate can hide a much narrower exit. On the inside
  // line the rack must be ready to turn as we clear the first face.
  // Reserve the actuator delay now, even if the straight approach is free.
  if(fabsf(turn)>.90f && copysignf(1.f,turn)*frame.offset>.28f){
    const int end=std::min(points-1,center+int(ceilf(2.25f/frame.spacing)));
    for(int j=exit;j<=end;++j){
      const float width=frame.ref[j].wall_hi-frame.ref[j].wall_lo;
      if(width>0 && width<2.15f){
        const float room=fmaxf(0.f,center*frame.spacing-brake_delay*speed);
        constexpr float ready=2.65f; // margin below the 2.8 m/s alignment limit
        return {approach,sqrtf(ready*ready+2.f*frame.brake*room)};
      }
    }
  }
  return {approach,frame.cap};
}

// A long path may stop being valid halfway through a tight passage.
// Start a short forward segment only when the entire swept path is
// observed and advances along the reference. The normal dynamic guard
// still checks the first command and its two braking envelopes.
// rejoin_bend 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Control rejoin_bend(const Frame& frame,const Memory& map,double stamp,Control previous){
  const State& car=frame.car;
  if(!(car.v>=0 && car.v<.68f && frame.spacing>0 && frame.brake>0 && frame.cap>=.75f) ||
     (fabsf(frame.offset)<.23f && fabsf(wrap(car.yaw-frame.ref[0].yaw))<.24f))return {};
  constexpr float speed=.75f;
  Control chosen{};
  float best=INFINITY;
  for(float lead:{car.steer,-.4f,.4f,-.24f,.24f,0.f}){
    for(float exit:{lead,0.f,-.4f,.4f}){
      State pose=advance(car,previous,.01f);
      float travel=0,cost=.04f*fabsf(lead-car.steer);
      int near=0;
      for(int step=0;step<84;++step){
        if(!observed_front(map,pose.x,pose.y,pose.yaw,stamp) ||
           footprint(map,pose,.065f)>.5f || gym_front_blocked(map,pose,.025f))break;
        if(step%12==0 && !stopping_arc_clear(map,pose))break;
        if(footprint(map,pose,.08f)>.5f || gym_front_blocked(map,pose,.04f))cost+=.009f;
        while(near+1<points){
          const auto& a=frame.ref[near];const auto& b=frame.ref[near+1];
          if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
          ++near;
        }
        if(travel>=.84f){
          const auto& r=frame.ref[near];
          const float drift=hypotf(pose.x-r.x,pose.y-r.y);
          const float lag=fabsf(wrap(pose.yaw-r.yaw));
          if(near*frame.spacing<.38f || drift>fmaxf(.55f,fabsf(frame.offset)+.10f) ||
             lag>.86f || !stopping_arc_clear(map,pose))break;
          cost+=drift+.50f*lag-.15f*near*frame.spacing;
          if(cost<best){chosen={lead,speed};best=cost;}
          break;
        }
        const Control cmd{travel<.38f?lead:exit,speed};
        for(int k=0;k<2;++k){
          pose=advance(pose,cmd,.01f);
          travel+=.01f*pose.v;
        }
      }
    }
  }
  return chosen;
}

// A measured gate on the exit can appear while the car is still
// crossing the lane at speed. A short motion path may point away
// from the turn and exhaust the available steering before the apex.
// fast_bend_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool fast_bend_entry(const Frame& f){
  const float lag=wrap(f.ref[0].yaw-f.car.yaw);
  if(f.car.v<=2.8f || fabsf(lag)<.40f || !(f.spacing>0))return false;
  const float side=copysignf(1.f,lag);
  const int next=std::min(points-1,int(ceilf(1.f/f.spacing)));
  return side*wrap(f.ref[next].yaw-f.car.yaw)>1.15f;
}

// After clearing an inside gate, a short local path can still aim at
// the outside wall while the rack is unwinding. Compare steering from
// the measured wheel, yaw rate and slip until the axle can follow the
// next tangent again. Require a growing heading error ahead.
// simulate_bend_exit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Control simulate_bend_exit(const Frame& frame,const Memory& memory,double stamp,
                               float slip,Control previous,float limit,float speed,
                               const std::vector<Obstacle>& gates){
  const auto& car=frame.car;
  const float lag=wrap(frame.ref[0].yaw-car.yaw);
  if(car.v<.55f || limit<.8f || fabsf(lag)<.22f)return {};
  const bool early=car.v>2.8f;
  if(early && (gates.empty() || !fast_bend_entry(frame)))return {};
  const int look=std::min(points-1,int(ceilf(1.f/frame.spacing)));
  const float direction=copysignf(1.f,lag);
  // The inside of a turn has a shorter radius. Start tracking the
  // tangent sooner when already displaced toward that wall. Keep the
  // full clearance, stopping-distance and terminal alignment checks.
  const bool inside=direction*frame.offset>.28f;
  if(!inside && fabsf(lag)<.44f)return {};
  if(direction*wrap(frame.ref[look].yaw-car.yaw)<(inside?.80f:.88f))return {};
  const float reach=inside?.62f:.80f;
  const float stop=stopping_distance(fmaxf(speed,car.v),6.f);
  if(stop>(early?2.40f:1.65f))return {};
  const float horizon=fmaxf(1.72f,stop+.07f);
  float best=INFINITY;
  Control chosen{};
  for(float lead:{.40f,.28f,.16f,.04f,-.10f,-.24f}){
    for(float offset:{0.f,-.28f,.28f}){
      DynamicState state{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},
                         {previous.steer,previous.steer}};
      Control trial{lead*direction,speed};
      float distance=0,cost=.12f*fabsf(trial.steer-previous.steer);
      int near=0;
      for(int tick=0;tick<155;++tick){
        const auto pose=basic(state);
        if(!std::isfinite(pose.x)||!std::isfinite(pose.y)||!std::isfinite(pose.yaw))break;
        while(near+1<points){
          const auto& a=frame.ref[near];const auto& b=frame.ref[near+1];
          if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
          ++near;
        }
        const auto& ref=frame.ref[near];
        const float cross=(pose.y-ref.y)*cosf(ref.yaw)-(pose.x-ref.x)*sinf(ref.yaw);
        const float heading=wrap(ref.yaw-pose.yaw);
        if(tick%2==0){
          if(footprint(memory,pose,.085f)>.5f || gym_front_blocked(memory,pose,.055f))break;
          // A partial return may only fill one side of the square. Use
          // the same measured box clearance as the verified bend path.
          if(!gates.empty()){
            PathPoint p{};p.x=pose.x;p.y=pose.y;p.yaw=pose.yaw;
            if(std::any_of(gates.begin(),gates.end(),[&](const Obstacle& gate){
                 return pair_passage::box_gap(p,gate)<.10f;
               }))break;
          }
          if(distance<=stop && !observed_front(memory,pose.x,pose.y,pose.yaw,stamp))break;
          if(tick%20==0 && !stopping_arc_clear(memory,pose))break;
          if(footprint(memory,pose,.15f)>.5f || gym_front_blocked(memory,pose,.11f))cost+=.045f;
          cost+=.008f*(cross*cross+.8f*heading*heading);
          if(distance>=horizon){
            if(near*frame.spacing<1.05f || fabsf(heading)>.58f || fabsf(cross)>.79f ||
               !stopping_arc_clear(memory,pose))break;
            cost+=.55f*cross*cross+.8f*heading*heading-.07f*near*frame.spacing;
            if(cost<best){best=cost;chosen={lead*direction,speed};}
            break;
          }
        }
        if(distance>=.32f && tick%2==0){
          const int aim=std::min(points-1,near+int(ceilf(reach/frame.spacing)));
          const auto& target=frame.ref[aim];
          const float d=clamp(offset*direction,target.lo,target.hi);
          const float x=target.x-d*sinf(target.yaw)-pose.x;
          const float y=target.y+d*cosf(target.yaw)-pose.y;
          trial.steer=clamp(atan2f(.6604f*(y*cosf(pose.yaw)-x*sinf(pose.yaw)),
                                   fmaxf(.02f,x*x+y*y)),-.4f,.4f);
        }
        state=physics_step(state,trial,Vehicle{});
        distance+=.01f*pose.v;
      }
    }
  }
  return chosen;
}

// An alignment correction can span several metres of a wide bend.
// Test the higher speed with the same steering delay, buffered footprint,
// visibility and braking checks. Keep the slow option for short approaches.
// align_bend_exit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Control align_bend_exit(const Frame& frame,const Memory& memory,double stamp,
                               float slip,Control previous,float limit,
                               const std::vector<Obstacle>& gates={}){
  // Retain the same steering, stop and footprint tests for the extra
  // speed candidate. It must also fit the limited visible exit distance.
  if(limit>2.8f && fabsf(slip)<.12f && fabsf(frame.car.steer)<.30f){
    const auto open=simulate_bend_exit(frame,memory,stamp,slip,previous,limit,fminf(limit,3.f),gates);
    if(open.speed>0)return open;
  }
  if(limit>2.35f){
    const auto brisk=simulate_bend_exit(frame,memory,stamp,slip,previous,limit,fminf(limit,2.80f),gates);
    if(brisk.speed>0)return brisk;
  }
  if(limit>=2.2f){
    const auto faster=simulate_bend_exit(frame,memory,stamp,slip,previous,limit,fminf(limit,2.35f),gates);
    if(faster.speed>0)return faster;
  }
  return simulate_bend_exit(frame,memory,stamp,slip,previous,limit,fminf(limit,1.5f),gates);
}

struct RaceLine {bool clear;float speed;};
// inspect_race_line 함수는 KN_Yeon 담당 (Git 이력 기준)
inline RaceLine inspect_race_line(const Frame& frame,const Memory& m,double stamp,
                                  float approach_cap,const TrackerEnvelope* envelope){
  const float v=fmaxf(0.f,frame.car.v);
  bool race_clear=fabsf(frame.offset)<.14f&&fabsf(wrap(frame.car.yaw-frame.ref[0].yaw))<.18f;
  if(envelope){
    const float heading=wrap(frame.car.yaw-frame.ref[0].yaw);
    const float drift=envelope->speed*brake_delay*fabsf(sinf(heading));
    race_clear=race_clear && fabsf(frame.offset)+drift<.14f;
  }
  const float stop=envelope?envelope->stop:stopping_distance(v,frame.brake);
  const float handoff=fmaxf(2.2f+.65f*v,stop);
  // Inspect the whole cruise frame for acceleration and downstream curves.
  // A distant obstruction caps Race speed; Avoid takes over when it is in reach.
  const float horizon=envelope?(points-1)*frame.spacing:
    std::min(5.5f,1.5f+.25f*v+v*v/(2*frame.brake))+.5f;
  float race_visible=0,curve_cap=frame.cap;bool visibility_open=true;
  for(int i=0;i<points && i*frame.spacing<=horizon;++i){
    const float along=i*frame.spacing;
    const auto& r=frame.ref[i];State s{r.x,r.y,r.yaw,envelope?v:0.f};
    if(footprint(m,s,.11f)>.5f || gym_front_blocked(m,s,.06f)){
      if(!envelope || along<=handoff)race_clear=false;
      break;
    }
    if(i<points-1){
      const float k=wrap(frame.ref[i+1].yaw-r.yaw)/frame.spacing;
      const float local=sqrtf(frame.lateral_accel/fmaxf(.01f,fabsf(k)));
      curve_cap=fminf(curve_cap,sqrtf(local*local+2*frame.brake*fmaxf(0.f,i*frame.spacing-.20f*frame.car.v)));
    }
    if(frame.spacing>station_step && i>0){
      const auto& prev=frame.ref[i-1];
      const int count=int(ceilf(frame.spacing/station_step));
      bool blocked=false;
      for(int j=1;j<count;++j){
        const float t=float(j)/count;
        State mid{prev.x+t*(r.x-prev.x),prev.y+t*(r.y-prev.y),prev.yaw+t*wrap(r.yaw-prev.yaw),v};
        if(footprint(m,mid,.11f)>.5f || gym_front_blocked(m,mid,.06f)){
          if(along-(1.f-t)*frame.spacing<=handoff)race_clear=false;
          blocked=true;
          break;
        }
        if(visibility_open)visibility_open=observed_front(m,mid.x,mid.y,mid.yaw,stamp);
      }
      if(blocked)break;
    }
    if((envelope || i>=2) && visibility_open){
      visibility_open=observed_front(m,r.x,r.y,r.yaw,stamp);
      if(visibility_open)race_visible=i*frame.spacing;
    }
  }
  const float speed_cap=std::min({curve_cap,approach_cap,braking_cap(race_visible,frame.brake)});
  if(envelope && race_visible<stop)race_clear=false;
  return {race_clear,speed_cap};
}
}
