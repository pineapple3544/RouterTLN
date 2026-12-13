#pragma once
#include "el/scenario_plan.hpp"
#include <algorithm>

namespace el::scenario {
constexpr float tracker_cruise_cap=9.f;
constexpr float brake_delay=.20f, stop_margin=.12f, passage_entry_speed=3.25f;

// stopping_distance 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float stopping_distance(float v,float brake){
  return stop_margin+brake_delay*v+v*v/(2.f*brake);
}
// braking_cap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float braking_cap(float distance,float brake){
  const float delay_speed=brake*brake_delay;
  return fmaxf(0.f,sqrtf(delay_speed*delay_speed+2*brake*fmaxf(0.f,distance-stop_margin))-delay_speed);
}
// This is a kinematic steering request, not a change in tyre friction.
// Raise it only when both shoulders of the reference are observed, the
// axle is on course and the measured motion follows the body heading.
// The two independent stopping rollouts still use the original vehicle.
// reference_lateral_request 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float reference_lateral_request(float nominal,float verified,float offset,float slip){
  if(!std::isfinite(verified) || !std::isfinite(offset) || !std::isfinite(slip))return nominal;
  const float room=clamp((verified-1.2f)/1.4f,0.f,1.f);
  const float centered=clamp((.18f-fabsf(offset))/.08f,0.f,1.f);
  const float settled=clamp((.12f-fabsf(slip))/.06f,0.f,1.f);
  return nominal*(1.f+.24f*room*centered*settled);
}
// A lower speed setpoint takes time to reach. Preserve its braking demand
// while admitting only the wheel angle supported by the present axle speed.
// reachable_tracking_command 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Control reachable_tracking_command(Control requested,float speed,float lateral_accel){
  const float limit=atan2f(.3302f*lateral_accel,speed*speed);
  requested.steer=clamp(requested.steer,-limit,limit);
  return requested;
}
// Bicycle-model cornering limit for the steering actually requested by RaceTLN.
// race_steering_cap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float race_steering_cap(float steer,float lateral_accel){
  return sqrtf(lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(steer))));
}
// Leave room for a planner update and a control tick after the verified stop.
// Bound work by the usable sensor range and reserve space for the nose.
// cruise_spacing 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float cruise_spacing(float speed,float brake,float period,float sensor_range=18.f){
  const float length=stopping_distance(speed,brake)+speed*(period+.025f)+station_step;
  return clamp(length/(points-1),station_step,fmaxf(station_step,(fminf(18.f,sensor_range)-.75f)/(points-1)));
}
// approach_distance 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float approach_distance(float speed,float brake){
  return 1.f+brake_delay*speed+fmaxf(0.f,speed*speed-passage_entry_speed*passage_entry_speed)/(2.f*brake);
}
// approach_speed 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float approach_speed(float distance,float speed,float brake){
  const float remaining=fmaxf(0.f,distance-1.f-brake_delay*speed);
  return sqrtf(passage_entry_speed*passage_entry_speed+2.f*brake*remaining);
}

// A newly visible face may invalidate an otherwise smooth path before
// its next refresh. Apply the stopping budget directly to the actuator.
// A close pair needs room to change passing side. Fade the limit as the
// measured face clears the front corner, even while its track is retained.
// forward_clearance_cap 함수는 KN_Yeon 담당
template<class Boxes>
inline float forward_clearance_cap(const State& car,const Boxes& boxes,
                                   float cap,float brake,double stamp){
  const float cs=cosf(car.yaw),sn=sinf(car.yaw);
  const float ceiling=cap;
  for(const auto& b:boxes){
    const float dx=b.x-car.x,dy=b.y-car.y;
    const float ahead=cs*dx+sn*dy,side=fabsf(cs*dy-sn*dx);
    if(ahead<=.32f || ahead>6.2f || stamp-b.stamp>.42)continue;
    const float edge=side-.707107f*b.size;
    if(edge>.75f)continue;
    bool pair=false;
    for(const auto& other:boxes){
      if(&other==&b || stamp-other.stamp>.42)continue;
      const float x=other.x-b.x,y=other.y-b.y;
      if(x*x+y*y<1.65f*1.65f && ahead+cs*x+sn*y>.05f){pair=true;break;}
    }
    const float lateral=clamp((edge-.20f)/.55f,0.f,1.f);
    const float entry=pair?3.35f:3.85f;
    const float space=fmaxf(0.f,ahead-(pair?1.08f:.86f)-.16f*car.v);
    const float approach=sqrtf(entry*entry+2.f*fminf(brake,7.25f)*space);
    const float release=clamp((1.20f-ahead)/.88f,0.f,1.f);
    const float fade=fmaxf(lateral,release);
    cap=fminf(cap,approach+fade*(ceiling-approach));
  }
  return cap;
}

// A box behind the next bend can lie outside the straight-ahead sensor
// corridor. Brake against the remaining path distance as well, preserving
// the release for a box already alongside. The speed window only constrains
// the approach; the scanned clearance checks still decide the actual pass.
// curved_approach_cap 함수는 KN_Yeon 담당
inline float curved_approach_cap(float station,float ahead,float distance,
                                 float size,float speed,float brake,float cap){
  if(station<.05f || ahead<=.34f)return cap;
  const float release=clamp((1.42f-fminf(station,ahead))/.98f,0.f,1.f);
  const float edge=distance-.707107f*size;
  const float space=clamp((edge-.40f)/.65f,0.f,1.f);
  const float room=fmaxf(0.f,station-.84f-.178f*speed);
  const float limit=sqrtf(3.93f*3.93f+2.f*fminf(7.45f,brake)*room);
  if(limit>=cap)return cap;
  return limit+fmaxf(release,space)*(cap-limit);
}

// Continue steering down the currently observed path when rolling out
// a stop. No waypoint beyond the verified prefix may be used as a target.
struct BrakeGuide {
  std::array<std::array<float,2>,points> xy{};
  int count=0;
  float slip=0;

  // steering 함수는 KN_Yeon 담당
  float steering(const State& car,int& cursor) const {
    if(count<2 || count>points || cursor<0 || cursor>=count)return car.steer;
    const float look=.47f+.135f*fmaxf(0,car.v);
    const float sn=sinf(car.yaw),cs=cosf(car.yaw);
    float dx=0,dy=0;
    for(;cursor<count;++cursor){
      dx=xy[cursor][0]-car.x;dy=xy[cursor][1]-car.y;
      if((dx*dx+dy*dy>=look*look && cs*dx+sn*dy>.05f) || cursor+1==count)break;
    }
    if(cs*dx+sn*dy<.25f)return car.steer;
    return clamp(atan2f(.6604f*(cs*dy-sn*dx),fmaxf(.02f,dx*dx+dy*dy)),-.4f,.4f);
  }
};

// Distances follow the faster of the measured speed and the speed reachable
// before the next plan. Lowering the requested ceiling cannot shorten a stop.
struct TrackerEnvelope {
  BrakeGuide guide{};
  float speed=0,command_cap=0,accel=0,brake=0,period=0,stop=0,approach=0,spacing=station_step;
  float plan_age=0,preview=0,race_dwell=0,transition_window=0;
};
// tracker_envelope 함수는 KN_Yeon 담당 (Git 이력 기준)
inline TrackerEnvelope tracker_envelope(float measured,float cap,float accel,float brake,
                                        float period,float max_age,float sensor_range=18.f){
  TrackerEnvelope e;
  const float v=fmaxf(0.f,measured);
  // Request a new plan before travelling one body length, within scheduler limits.
  e.period=fminf(period,fmaxf(.05f,.58f/fmaxf(.1f,v)));
  e.command_cap=std::min({cap,tracker_cruise_cap,braking_cap(fminf(18.f,sensor_range)-.75f,brake)});
  e.speed=fmaxf(v,fminf(e.command_cap,v+accel*e.period));
  e.accel=accel;
  e.brake=brake;
  e.stop=stopping_distance(e.speed,brake);
  e.approach=approach_distance(e.speed,brake);
  e.spacing=cruise_spacing(e.speed,brake,e.period,sensor_range);
  e.plan_age=fminf(max_age,brake_delay+e.period+.3302f/fmaxf(.1f,e.speed));
  // Increase anticipation from the actuator delay by at most one control
  // interval as braking time grows. The physical brake is simulated separately.
  const float braking_time=e.speed/brake;
  e.preview=brake_delay+fminf(.025f,e.period)*braking_time/(braking_time+brake_delay);
  e.race_dwell=e.preview;
  e.transition_window=fminf(.25f,.58f/fmaxf(.1f,e.speed));
  return e;
}
// A rollout that can stop under both previews need not use the same
// speed for a shallow pass and a near-lock chicane. Keep the original
// narrow-passage cap whenever the extra buffer is absent.
// clearance_pace 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float clearance_pace(float margin,float steer,bool stopped_clear,bool narrow){
  const float crawl=1.6f+5.f*fmaxf(0.f,margin-.055f);
  if(narrow || !stopped_clear)return crawl;
  const float clearance=clamp((margin-.10f)/.05f,0.f,1.f);
  const float steering=clamp((.32f-fabsf(steer))/.16f,0.f,1.f);
  return crawl+.85f*clearance*steering;
}

// Plan to slow before a sharp bend also when the visible bypass itself
// is straight. A box may temporarily hide the high curvature exit.
// exit_braking_cap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float exit_braking_cap(const Frame& frame){
  float limit=frame.cap;
  for(int i=2;i+2<points && i*frame.spacing<=3.f;++i){
    const float k=fabsf(wrap(frame.ref[i+2].yaw-frame.ref[i-2].yaw))/(4.f*frame.spacing);
    if(k<.28f)continue;
    const float free=fmaxf(0.f,i*frame.spacing-.16f*frame.car.v);
    limit=fminf(limit,sqrtf(frame.lateral_accel/k+2*frame.brake*free));
  }
  return limit;
}

// A late observation behind an inside wall can need an immediate change
// of passing side. Reach a speed the chicane tracker can accept before a
// tight apex. The reserve fades continuously for gentle bends.
// steering_reserve_cap 함수는 KN_Yeon 담당
inline float steering_reserve_cap(const Frame& frame,float* setup_weight=nullptr){
  if(setup_weight)*setup_weight=0.f;
  if(!(frame.spacing>0.f))return 0.f;
  float cap=frame.cap;
  for(int j=2;j+2<points;++j){
    const float k=fabsf(wrap(frame.ref[j+2].yaw-frame.ref[j-2].yaw))/(4.f*frame.spacing);
    const float sharp=clamp((k-.82f)/.20f,0.f,1.f);
    if(sharp<=0.f)continue;
    // A high yaw rate from the preceding turn can carry the axle
    // across the entry before the next passage becomes observable.
    // Brake in two steps and ease out of high-speed yaw compensation.
    const float ahead=j*frame.spacing;
    const float setup=sharp*clamp((4.35f-ahead)/1.35f,0.f,1.f);
    if(setup_weight)*setup_weight=fmaxf(*setup_weight,setup);
    const float approach=4.54f+(1.f-sharp)*2.60f;
    const float lead=fmaxf(0.f,ahead-2.39f-.15f*frame.car.v);
    cap=fminf(cap,sqrtf(approach*approach+2.f*fminf(frame.brake,5.95f)*lead));
    const float pace=4.01f+(1.f-sharp)*2.45f;
    const float room=fmaxf(0.f,j*frame.spacing-1.29f-.145f*frame.car.v);
    cap=fminf(cap,sqrtf(pace*pace+2.f*fminf(frame.brake,6.1f)*room));
  }
  return cap;
}

// tracker_lookahead 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float tracker_lookahead(float speed,bool tight){
  return tight?clamp(.38f+.09f*speed,.38f,.90f):.45f+.16f*clamp(speed,0.f,tracker_cruise_cap);
}
}
