#pragma once
#include "el/scenario_plan.hpp"

namespace el::scenario {
constexpr float tracker_cruise_cap=5.5f;
constexpr float previous_cruise_cap=4.6f;
constexpr float brake_delay=.20f, stop_margin=.12f, passage_entry_speed=3.25f;

inline bool use_long_preview(bool tracker,float cap){return tracker && cap>previous_cruise_cap;}
inline float stopping_distance(float v,float brake){
  return stop_margin+brake_delay*v+v*v/(2.f*brake);
}
inline float braking_cap(float distance,float brake){
  const float delay_speed=brake*brake_delay;
  return fmaxf(0.f,sqrtf(delay_speed*delay_speed+2*brake*fmaxf(0.f,distance-stop_margin))-delay_speed);
}
// Bicycle-model cornering limit for the steering actually requested by RaceTLN.
inline float race_steering_cap(float steer,float lateral_accel){
  return sqrtf(lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(steer))));
}
// Leave room for a planner update and a control tick after the verified stop.
// The snapshot extends 8.5 m in each direction. Leave room for the nose and padding.
inline float cruise_spacing(float cap,float brake,float period){
  const float length=stopping_distance(cap,brake)+cap*(period+.025f)+station_step;
  return clamp(length/(points-1),station_step,7.75f/(points-1));
}
inline float approach_distance(float speed,float brake){
  return 1.f+brake_delay*speed+fmaxf(0.f,speed*speed-passage_entry_speed*passage_entry_speed)/(2.f*brake);
}
inline float approach_speed(float distance,float speed,float brake){
  const float remaining=fmaxf(0.f,distance-1.f-brake_delay*speed);
  return sqrtf(passage_entry_speed*passage_entry_speed+2.f*brake*remaining);
}
}
