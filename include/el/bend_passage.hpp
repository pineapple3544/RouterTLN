#pragma once
#include "el/pair_passage.hpp"
#include "el/passage_search.hpp"
#include "el/tracker_speed.hpp"

namespace el::scenario {
constexpr int bend_candidate=candidates+3;

struct BendGate {float x,y,yaw,station=0;};
using BendGates=std::vector<BendGate>;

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
inline bool bend_entry_room(const BendGates& gates,float station,float size){
  if(gates.empty() || station>=gates.back().station)return false;
  for(const auto& g:gates)if(fabsf(station-g.station)<.5f*size+.30f)return false;
  return true;
}

// Return the first comparable exit section after the reference turns both ways.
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
