#pragma once
#include "el/pair_passage.hpp"
#include "el/passage_search.hpp"
#include "el/tracker_speed.hpp"

namespace el::scenario {
constexpr int bend_candidate=candidates+3;

struct BendGate {float x,y,yaw,station=0,size=0;};
using BendGates=std::vector<BendGate>;

// locate_bend_gates 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool locate_bend_gates(const Path& route,BendGates& gates){
  if(gates.empty())return false;
  float previous=-1;
  for(auto& gate:gates){
    const auto cross=pair_passage::crossing(route,gate.x,gate.y,gate.yaw);
    if(!cross.end)return false;
    const auto& a=route.p[cross.end-1];const auto& b=route.p[cross.end];
    gate.station=a.s+cross.fraction*(b.s-a.s);
    if(gate.station<previous)return false;
    previous=gate.station;
  }
  const auto& end=route.p[points-1];const auto& gate=gates.back();
  return (end.x-gate.x)*cosf(gate.yaw)+(end.y-gate.y)*sinf(gate.yaw)>.50f;
}
// bend_entry_room 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool bend_entry_room(const BendGates& gates,float station){
  if(gates.empty() || station>=gates.back().station)return false;
  for(const auto& g:gates)if(fabsf(station-g.station)<.5f*g.size+.30f)return false;
  return true;
}

// Raise speed beside a measured gate only when both steering and
// footprint clearance leave room for tracking error. The delayed vehicle
// and the stopping arc are tested again for the proposed speed profile.
// bend_passage_limit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float bend_passage_limit(float curvature,float gap){
  const float reserve=clamp((gap-.11f)/.10f,0.f,1.f);
  const float steer=fabsf(atanf(.3302f*curvature));
  const float room=clamp((.395f-steer)/.13f,0.f,1.f);
  return 1.65f+.70f*fminf(reserve,room);
}

// A turn with wide exits does not require the same approach as a
// chicane. Use the narrowest measured cross-section around the gate,
// including the space the rear axle will occupy on the way out.
// bend_approach_limit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float bend_approach_limit(const Frame& f,int center){
  const int before=int(ceilf(.55f/f.spacing)),after=int(ceilf(1.05f/f.spacing));
  float width=INFINITY;
  for(int i=std::max(0,center-before);i<=std::min(points-1,center+after);++i)
    width=fminf(width,f.ref[i].wall_hi-f.ref[i].wall_lo);
  return 2.05f+.75f*clamp((width-1.80f)/.8f,0.f,1.f);
}

// A short, approximately aligned pair needs one usable corridor through
// both crossings. Compare the narrowest sections along the two sides.
// The result is a search preference only. The normal collision, steering
// and braking checks are still required for the resulting path.
// guide_short_pair 함수는 KN_Yeon 담당 (Git 이력 기준)
inline void guide_short_pair(const Frame& frame,const std::vector<MeasuredBlock>& blocks,
                             std::vector<PassPreference>& preferences){
  const MeasuredBlock* first=nullptr;
  const MeasuredBlock* second=nullptr;
  for(const auto& b:blocks){
    if(b.ahead<-.35f)continue;
    if(!first || b.ahead<first->ahead){second=first;first=&b;}
    else if(!second || b.ahead<second->ahead)second=&b;
  }
  if(!second || !first->fresh || !second->fresh || first->ahead<.35f || first->ahead>3.f)return;
  const float space=second->ahead-first->ahead;
  if(space<.6f || space>1.5f || fabsf(first->lateral-second->lateral)>.38f ||
     fabsf(wrap(first->yaw-second->yaw))>.65f)return;
  const int lo=int((first->ahead-.25f)/frame.spacing);
  const int hi=int(ceilf((second->ahead+.35f)/frame.spacing));
  if(lo<0 || hi>=points)return;
  float left=INFINITY,right=INFINITY;
  for(int i=lo;i<=hi;++i){
    const auto& r=frame.ref[i];
    const float u=clamp((i*frame.spacing-first->ahead)/space,0.f,1.f);
    const float d=first->lateral+u*(second->lateral-first->lateral);
    left=fminf(left,r.wall_hi-d);
    right=fminf(right,d-r.wall_lo);
  }
  // The outer radius of either box, full vehicle width, tracking
  // allowance on both sides and an additional steering reserve.
  const float needed=.707107f*fmaxf(first->box.size,second->box.size)+.2032f+.30f+.12f;
  if(fmaxf(left,right)<needed || fabsf(left-right)<.12f)return;
  const float bias=clamp(12.f*(left-right),-4.f,4.f);
  for(const auto* b:{first,second})
    preferences.push_back({b->box.x,b->box.y,cosf(b->yaw),sinf(b->yaw),bias});
}

// A gate just beyond a sharp turn can be passable only on the
// outside. Leave room to unwind the wheel after crossing it, even
// when a second gate is still hidden at the apex.
// guide_turn_exit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline void guide_turn_exit(const Frame& frame,const std::vector<MeasuredBlock>& blocks,
                            std::vector<PassPreference>& preferences){
  const MeasuredBlock* first=nullptr;
  for(const auto& b:blocks)if(b.ahead>-.35f && (!first || b.ahead<first->ahead))first=&b;
  if(!first || !first->fresh || first->ahead<1.f || first->ahead>3.6f)return;
  const int gate=int(std::lround(first->ahead/frame.spacing));
  if(gate>=points)return;
  const float radius=.3302f/tanf(.38f);
  const int prior=std::max(0,gate-int(std::lround(2*radius/frame.spacing)));
  const auto& end=frame.ref[gate];
  const float turn=wrap(end.yaw-frame.ref[prior].yaw);
  if(fabsf(turn)<.9f)return;
  const float side=turn>0?-1.f:1.f;
  // The wall normal at the box can miss the inside wall tip by one
  // sample. Check the approach up to the nose length before the crossing.
  const int nose=int(ceilf(.44f/frame.spacing));
  float left=INFINITY,right=INFINITY;
  for(int j=std::max(0,gate-nose);j<=gate;++j){
    left=fminf(left,frame.ref[j].wall_hi-first->lateral);
    right=fminf(right,first->lateral-frame.ref[j].wall_lo);
  }
  const float inner=side<0?left:right,outer=side<0?right:left;
  const float needed=.707107f*first->box.size+.2032f+.30f;
  const auto& center=frame.ref[(gate+prior)/2];
  // A gate after the apex can have room on the inside, but too little
  // space to merge back from the outside. Prefer turning in before
  // the apex when the exit narrows along the length of the vehicle.
  const int after=gate+int(ceilf(.58f/frame.spacing));
  if(after<points && fabsf(first->lateral)<.4f){
    float near_inside=INFINITY,far_outside=INFINITY;
    for(int j=std::max(0,gate-int(ceilf(.25f/frame.spacing)));j<=after;++j){
      const auto& section=frame.ref[j];
      const float l=section.wall_hi-first->lateral,r=first->lateral-section.wall_lo;
      near_inside=fminf(near_inside,side<0?l:r);
      far_outside=fminf(far_outside,side<0?r:l);
    }
    if(near_inside>needed+.06f && far_outside<needed){
      const float tx=cosf(center.yaw),ty=sinf(center.yaw);
      const float room=side<0?center.wall_hi:-center.wall_lo;
      const float offset=clamp(room-.38f,0.f,.20f);
      preferences.push_back({center.x+side*offset*ty,center.y-side*offset*tx,tx,ty,-side*3.f});
      preferences.push_back({first->box.x,first->box.y,cosf(first->yaw),sinf(first->yaw),-side*3.f});
      return;
    }
  }
  if(outer<needed+.15f || inner>needed)return;
  const float width=side<0?-center.wall_lo:center.wall_hi;
  const float offset=fminf(width-.42f,first->lateral*side+needed);
  if(offset<.45f)return;
  const float tx=cosf(center.yaw),ty=sinf(center.yaw);
  preferences.push_back({center.x-side*offset*ty,center.y+side*offset*tx,tx,ty,side*3.2f});
}

// A second gate on entry to a blind turn needs a reachable exit. When
// the measured widths favour opposite sides, consider the outside of that
// turn before passing the first gate. A stale or in-between box breaks the pair.
// outside_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
inline const MeasuredBlock* outside_entry(const Frame& frame,const std::vector<MeasuredBlock>& blocks,
                                          const std::vector<PassPreference>& preferences){
  const MeasuredBlock* first=nullptr;
  const MeasuredBlock* second=nullptr;
  for(const auto& b:blocks){
    if(b.ahead<-.35f)continue;
    if(!first || b.ahead<first->ahead){second=first;first=&b;}
    else if(!second || b.ahead<second->ahead)second=&b;
  }
  if(!first || !second || !first->fresh || !second->fresh || first->ahead>3.5f ||
     second->ahead-first->ahead<.75f || second->ahead-first->ahead>2.f ||
     second->ahead>5.f || fabsf(second->lateral)>.35f)return nullptr;
  const int exit=std::min(points-1,int(ceilf((second->ahead+1.5f)/frame.spacing)));
  const float turn=wrap(frame.ref[exit].yaw-second->yaw);
  if(fabsf(turn)<.75f)return nullptr;
  auto preference=[&](const MeasuredBlock& b){
    for(const auto& side:preferences)
      if(hypotf(b.box.x-side.x,b.box.y-side.y)<.10f)return side.bias;
    return 0.f;
  };
  const float sense=copysignf(1.f,turn);
  if(preference(*first)*sense<1.f || preference(*second)*sense>-.5f)return nullptr;
  return second;
}

// plan_outside_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Path plan_outside_entry(const Frame& frame,MapView map,const PassageField& field,
                               const MeasuredBlock& block){
  const int exit=std::min(points-1,int(ceilf((block.ahead+1.5f)/frame.spacing)));
  const int side=wrap(frame.ref[exit].yaw-block.yaw)>0?-1:1;
  const PassageGate gate{block.box.x,block.box.y,cosf(block.yaw),sinf(block.yaw),side};
  constexpr float entry_speed=2.05f;
  const float stop=stopping_distance(frame.car.v,frame.brake);
  for(float reserve:{.075f,.025f}){
    auto path=search_clearance_class(frame,map,field,reserve,nullptr,-1,false,true,&gate,entry_speed);
    if(path.candidate<0)continue;
    const auto pass=pair_passage::crossing(path,gate.x,gate.y,block.yaw);
    if(!pass.end || pass.lateral*side<.32f || path.p[pass.end].s+.50f>path.p[points-1].s)continue;
    if(!pair_passage::verified(path,map,pass,stop,0.f,false))continue;
    for(auto& p:path.p)if(p.s<path.p[pass.end].s+.5f)p.speed=fminf(p.speed,entry_speed);
    path.candidate=bend_candidate;
    return path;
  }
  return {};
}

// Return the first comparable exit section after the reference turns both ways.
// bend_exit 함수는 KN_Yeon 담당 (Git 이력 기준)
inline int bend_exit(const Frame& frame,float ahead){
  float heading=0,low=0,high=0;
  int first_turn=0;
  for(int i=1;i<points-1;++i){
    heading+=wrap(frame.ref[i].yaw-frame.ref[i-1].yaw);
    low=fminf(low,heading);high=fmaxf(high,heading);
    if(!first_turn && high-low>.28f)first_turn=heading-low>.28f?1:-1;
    if(i*frame.spacing>ahead+.8f &&
       ((first_turn==1 && high-heading>.28f) || (first_turn==-1 && heading-low>.28f)))
      return std::min(points-2,i+int(ceilf(.45f/frame.spacing)));
  }
  return -1;
}

// Compare two speeds on the same entry, with the production vehicle model,
// steering delay and lookahead. Both must make progress to the same station.
// reachable_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool reachable_entry(const Frame& frame,MapView map,const PassageField& field,
                            const Path& path,float finish,float limit){
  const auto& car=frame.car;
  DynamicState state{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,frame.slip},
                     {car.steer,car.steer}};
  int near=0;
  Control command{car.steer,car.v};
  for(int tick=0;tick<200;++tick){
    const State pose=basic(state);
    while(near+1<points){
      const auto& a=path.p[near];const auto& b=path.p[near+1];
      if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
      ++near;
    }
    const auto& ref=path.p[near];
    if(!std::isfinite(pose.x) || !std::isfinite(pose.y) || hypotf(pose.x-ref.x,pose.y-ref.y)>.30f)return false;
    if(field.clearance(pose.x,pose.y)<.62f){
      PathPoint sample{};sample.x=pose.x;sample.y=pose.y;sample.yaw=pose.yaw;
      if(collision(map,{},sample,.055f))return false;
      sample.x+=.13f*cosf(pose.yaw);sample.y+=.13f*sinf(pose.yaw);
      if(collision(map,{},sample,.03f))return false;
    }
    if(ref.s>=finish)return true;
    if(tick%3==0){
      int aim=near;
      while(aim+1<points && path.p[aim].s-ref.s<tracker_lookahead(pose.v,true))++aim;
      const float dx=path.p[aim].x-pose.x,dy=path.p[aim].y-pose.y;
      command.steer=clamp(atan2f(.6604f*(dy*cosf(pose.yaw)-dx*sinf(pose.yaw)),
                                 fmaxf(.02f,dx*dx+dy*dy)),-.4f,.4f);
      command.speed=fminf(limit,fminf(ref.speed,path.p[std::min(near+2,points-1)].speed));
    }
    state=physics_step(state,command,Vehicle{});
  }
  return false;
}

// A close pair can share one committed turn, but passing the first obstacle
// changes the downstream view. Evaluate the next turn from the measured axle.
// first_pass_station 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float first_pass_station(const Path& path,const std::vector<MeasuredBlock>& blocks){
  float next=1.e6f;
  for(const auto& b:blocks){
    if(b.ahead<.20f)continue;
    const auto pass=pair_passage::crossing(path,b.box.x,b.box.y,b.yaw);
    if(!pass.end)continue;
    const auto& a=path.p[pass.end-1];const auto& z=path.p[pass.end];
    next=fminf(next,a.s+pass.fraction*(z.s-a.s));
  }
  return next;
}

// Reserve room to establish the turn before squeezing alongside an obstacle.
// Average over several map samples so a single noisy tangent cannot trigger it.
// sharp_obstacle_turn 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool sharp_obstacle_turn(const Frame& f,float station){
  const int center=std::max(0,int(station/f.spacing));
  const int span=std::max(2,int(ceilf(.55f/f.spacing)));
  const int lo=std::max(0,center-int(1.f/f.spacing));
  const int hi=std::min(points-1,center+int(1.6f/f.spacing));
  float turn=0;
  for(int i=lo+span;i<=hi;i+=span)
    turn+=fabsf(wrap(f.ref[i].yaw-f.ref[i-span].yaw));
  return turn>.95f;
}

// select_bend_passage 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Path select_bend_passage(const Frame& frame,MapView map,const PassageField& field,
                                const std::vector<MeasuredBlock>& blocks,const Path& nominal,bool close_pair=false,const Path* prior=nullptr){
  using namespace pair_passage;
  const MeasuredBlock* first=nullptr;
  for(const auto& b:blocks)
    if(b.ahead>0 && (!first || b.ahead<first->ahead))first=&b;
  if(!first || !first->fresh || first->ahead<.65f || first->ahead>3.1f)return nominal;
  const int finish=bend_exit(frame,first->ahead);
  if(finish<0)return nominal;
  const auto& end=frame.ref[finish];
  const MeasuredBlock* pair[]={first,first};
  const float stop=.12f+.20f*frame.car.v+frame.car.v*frame.car.v/(2*frame.brake);
  auto quality=[&](const Path& path,bool see_exit){
    if(path.candidate<0)return INFINITY;
    const auto exit=crossing(path,end.x,end.y,end.yaw);
    if(!exit.end || !verified(path,map,exit,stop,.035f,see_exit))return INFINITY;
    const auto score=measure(path,exit,frame,field,pair);
    if(score.box[0]<.05f)return INFINITY;
    return score.time+2.f*fmaxf(0.f,.18f-score.grid)+2.f*fmaxf(0.f,.14f-score.box[0]);
  };
  Path best=nominal;
  float best_cost=quality(nominal,false);
  const auto pass=nominal.candidate<0?Crossing{}:crossing(nominal,first->box.x,first->box.y,first->yaw);
  // Replan from the current axle when a fresh solution changes sides.
  // The prior supplies a side only. Its geometry, age and commands do not
  // carry over. Slightly narrower entries must still pass the full swept
  // check and a forward dynamics test at the speed we will request.
  if(prior && pass.end && !close_pair && !nominal.tight_dynamic){
    const auto before=crossing(*prior,first->box.x,first->box.y,first->yaw);
    if(before.end && before.lateral*pass.lateral<0){
      const int side=before.lateral>0?1:-1;
      const PassageGate gate{first->box.x,first->box.y,cosf(first->yaw),sinf(first->yaw),side};
      const PassageField guided(map,frame,{{gate.x,gate.y,gate.tx,gate.ty,6.f*side}});
      for(bool fine:{false,true}){
        auto joined=search_clearance_class(frame,map,guided,0.f,nullptr,-1,fine,false,&gate);
        if(joined.candidate<0)continue;
        const auto entry=crossing(joined,gate.x,gate.y,first->yaw);
        const auto exit=crossing(joined,end.x,end.y,end.yaw);
        if(!entry.end || entry.lateral*side<=0 || !exit.end ||
           !verified(joined,map,exit,stop,0.f,false))continue;
        const float end_s=joined.p[entry.end].s+.55f;
        constexpr float entry_cap=2.35f;
        if(!reachable_entry(frame,map,guided,joined,end_s,entry_cap))continue;
        for(auto& p:joined.p)if(p.s<=end_s)p.speed=fminf(p.speed,entry_cap);
        joined.candidate=bend_candidate;
        return joined;
      }
    }
  }
  for(int side:{-1,1}){
    if(pass.end && side*pass.lateral>0 && std::isfinite(best_cost))continue;
    const PassageGate gate{first->box.x,first->box.y,cosf(first->yaw),sinf(first->yaw),side};
    auto trial=search_clearance_class(frame,map,field,.075f,nullptr,-1,false,true,&gate);
    if(trial.candidate<0)continue;
    const auto actual=crossing(trial,gate.x,gate.y,first->yaw);
    if(!actual.end || actual.lateral*side<=0)continue;
    const float cost=quality(trial,pass.end!=0);
    if(cost+.055f<best_cost){
      // Dynamic integration alone does not require the tight-pair tracking cap.
      trial.tight_dynamic=close_pair || nominal.tight_dynamic;
      trial.candidate=bend_candidate;
      best=trial;best_cost=cost;
    }
  }
  if(best.candidate<0 || best.tight_dynamic || best.passage_reserve<.075f)return best;
  const auto entry=crossing(best,first->box.x,first->box.y,first->yaw);
  if(!entry.end)return best;
  const float finish_s=best.p[entry.end].s+.55f;
  if(finish_s>=best.p[points-2].s || reachable_entry(frame,map,field,best,finish_s,passage_entry_speed))
    return best;
  for(float speed:{.85f*passage_entry_speed,.70f*passage_entry_speed}){
    if(!reachable_entry(frame,map,field,best,finish_s,speed))continue;
    for(auto& p:best.p){
      if(p.s>finish_s)break;
      p.speed=fminf(speed,p.speed);
    }
    best.candidate=bend_candidate;
    break;
  }
  return best;
}
}
