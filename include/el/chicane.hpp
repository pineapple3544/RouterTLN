#pragma once

#include "el/tracker_clearance.hpp"

namespace el::scenario {

// A narrow S-bend can require changing sides *between* two obstacles.
// Use the measured chord as a local frame. A candidate holds an approach
// angle, turns across the chord, then unwinds before the rear clears it.
// Commands are replanned at the measured axle, not replayed by time.
class Chicane {
  struct Move {
    float lead=0,hold=0,lock=0,change=0;
    float score=INFINITY;
    // wheel 함수는 KN_Yeon 담당 (Git 이력 기준)
    float wheel(float x,float travelled)const{
      return x>=change?-.40f:travelled<hold?lead:lock;
    }
  };
  float mx=0,my=0,tx=0,ty=0,sign=0,radius=0,half=0,angle=0;
  double acquired=-1,updated=-1;
  State last{};
  float queued=0,planned_speed=0;
  Move prior{};
  bool approach_only=false,inside=false,refit=false;
  float brake=6.f,speed_limit=0;
  bool inner_option=false,outside_lane=false;
  Obstacle outer_first{},outer_second{};
  double outer_stamp=-1;
  float outer_side=0;
  float entry_heading=0,inward=0,entry_room=0;

  // along 함수는 KN_Yeon 담당 (Git 이력 기준)
  float along(const State& car)const{return tx*(car.x-mx)+ty*(car.y-my);}
  // lateral 함수는 KN_Yeon 담당 (Git 이력 기준)
  float lateral(const State& car)const{return sign*(tx*(car.y-my)-ty*(car.x-mx));}
  // Both the propagated heading and measured chord angle lie in
  // [-pi, pi]. One correction suffices inside the search loop.
  // relative_heading 함수는 KN_Yeon 담당 (Git 이력 기준)
  float relative_heading(float yaw)const{
    const float delta=yaw-angle;
    return sign*(delta>pi?delta-2.f*pi:delta< -pi?delta+2.f*pi:delta);
  }
  // The steering reversal needs wheel travel in both directions.
  // Spend extra speed on the entry, then settle before that reversal.
  // pace 함수는 KN_Yeon 담당 (Git 이력 기준)
  float pace(float x,float speed)const{
    if(inside || outside_lane)return speed;
    const float turn=speed<=2.15f?speed:fminf(speed,1.94f+.66f*clamp((-x-.48f)/.82f,0.f,1.f));
    // Restore speed as the steering unwinds. The new commands and
    // braking arcs are checked by the same rollout as the entry.
    return fminf(speed_limit,turn+.68f*clamp((x+.04f)/.57f,0.f,1.f));
  }
  // gap 함수는 KN_Yeon 담당 (Git 이력 기준)
  float gap(float x,float y,float c,float s)const{
    const float u=x*c+y*s;
    const float dx=fmaxf(0.f,u>0?u-.45f:-u-.29f);
    const float dy=fmaxf(0.f,fabsf(y*c-x*s)-.1016f);
    return sqrtf(dx*dx+dy*dy)-radius;
  }

  // The many turn-in distances at a given approach angle share
  // the identical prefix. Cache only unobserved ranking work, never a
  // clearance decision or a command. The full replay is independent.
  struct Prefix {
    DynamicState state{};
    float distance=0,reserve=1;
    int tick=0;
  };

  // First rank in the obstacle frame. Only fully checked rollouts may
  // supply a command. The normal independent command guard still runs.
  // simulate 함수는 KN_Yeon 담당 (Git 이력 기준)
  float simulate(const DynamicState& initial,const Move& move,float speed,
                 const Memory* map,double stamp,Prefix* prefix=nullptr)const{
    DynamicState state=initial;
    float distance=0,reserve=1.f,mid_heading=0;
    float approach_cost=0;
    bool entry=along(basic(initial))>=-half;
    const float stop=stopping_distance(fmaxf(initial.z[3],pace(along(basic(initial)),speed)),6.f);
    bool crossed=along(basic(initial))>=0;
    int start=0;
    if(prefix && prefix->tick){
      state=prefix->state;
      distance=prefix->distance;reserve=prefix->reserve;start=prefix->tick;
    }
    for(int tick=start;tick<360;++tick){
      const auto pose=basic(state);
      const float x=along(pose),y=lateral(pose),h=relative_heading(pose.yaw);
      if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(h) ||
         h>1.68f || h< -2.75f || distance>6.f)return INFINITY;
      if(prefix && (distance>=move.hold || x>=-half)){
        *prefix={state,distance,reserve,tick};
        prefix=nullptr;
      }
      if(tick%2==0){
        // Beyond the body radius plus the largest scored reserve
        // neither box can affect ranking. Map tests still run.
        if(fabsf(x)<half+radius+.64f && fabsf(y)<radius+.64f){
          const float c=cosf(h),s=sinf(h);
          reserve=fminf(reserve,fminf(gap(-half-x,-y,c,s),gap(half-x,-y,c,s)));
          if(reserve<.016f)return INFINITY;
        }
        if(map){
          if(footprint(*map,pose,.075f)>.5f || gym_front_blocked(*map,pose,.045f))return INFINITY;
          if(distance<=stop && !observed_front(*map,pose.x,pose.y,pose.yaw,stamp))return INFINITY;
          if(tick%14==0 && !stopping_arc_clear(*map,pose))return INFINITY;
        }
      }
      if(!entry && x>=-half){
        // Reserve the outside of the first turn for the delayed reversal.
        // Approaching too close leaves no room for a correction at the gap.
        // Once the second face is measured, a close pair needs lateral
        // reserve at the first one for the delayed steering reversal.
        // Apply the tighter target while there is room to change the entry.
        if(count>1 && !approach_only && half<.67f && along(basic(initial))< -half-.78f &&
           y>-(radius+.25f))return INFINITY;
        approach_cost=1.45f*fabsf(y+.63f+entry_room)+.4f*fabsf(h-.45f);
        // Before the exit is visible, leave room to adjust the crossing
        // when the first support line shifts or the second face appears.
        if(approach_only && inward<=.06f)approach_cost+=8.f*fmaxf(0.f,y+.58f);
        if(entry_room>0)approach_cost+=5.f*fmaxf(0.f,y+.55f+entry_room);
        entry=true;
      }
      if(!crossed && x>=0){
        if(h<.64f || fabsf(y)>.24f)return INFINITY;
        crossed=true;
        mid_heading=h;
      }
      if(x>.96f && distance>stop+.025f){
        if(y<.29f || y>1.08f || fabsf(h)>.95f ||
           (map && !stopping_arc_clear(*map,pose)))return INFINITY;
        return approach_cost+.55f*fabsf(mid_heading-1.16f)+.3f*fabsf(y-.63f)+.18f*fabsf(h+.25f)
             -3.f*fminf(.16f,reserve)+8.f*fmaxf(0.f,.07f-reserve)+.06f*distance
             +.06f*fabsf(sign*move.wheel(along(basic(initial)),0)-initial.z[2]);
      }
      state=physics_step(state,{sign*move.wheel(x,distance),pace(x,speed)},Vehicle{});
      distance+=.01f*pose.v;
    }
    return INFINITY;
  }

  struct Sample { State pose; float wheel; };
  std::array<Sample,360> route{};
  int count=0;

  // Keep the complete verified turn. A late scan can change which
  // steering samples are reachable in an open-loop replay, even if
  // the axle can still track the same route with feedback.
  // remember 함수는 KN_Yeon 담당 (Git 이력 기준)
  void remember(DynamicState state,const Move& move,float speed){
    float distance=0;
    count=0;
    while(count<int(route.size()) && distance<6.f){
      const auto car=basic(state);
      const float x=along(car);
      if(x>.96f)break;
      const float wheel=sign*move.wheel(x,distance);
      route[count++]={car,wheel};
      state=physics_step(state,{wheel,pace(x,speed)},Vehicle{});
      distance+=.01f*car.v;
    }
  }

  // track 함수는 KN_Yeon 담당 (Git 이력 기준)
  Control track(DynamicState state,const Memory& map,double stamp,float speed)const{
    const float stop=stopping_distance(fmaxf(state.z[3],pace(along(basic(state)),speed)),6.f);
    float distance=0;
    Control first{};
    int i=0;
    float nearest=INFINITY;
    for(int k=0;k<count;++k){
      const auto& p=route[k].pose;
      const float d=hypotf(state.z[0]-p.x,state.z[1]-p.y);
      if(d<nearest){nearest=d;i=k;}
    }
    if(nearest>.13f)return {};
    for(int tick=0;tick<180;++tick){
      const auto pose=basic(state);
      if(!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw))return {};
      while(i+1<count){
        const auto& a=route[i].pose;const auto& b=route[i+1].pose;
        if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
        ++i;
      }
      const auto& ref=route[i];
      const float dx=pose.x-ref.pose.x,dy=pose.y-ref.pose.y;
      const float cross=dy*cosf(ref.pose.yaw)-dx*sinf(ref.pose.yaw);
      const float heading=wrap(ref.pose.yaw-pose.yaw);
      if(i+1<count && (hypotf(dx,dy)>.13f || fabsf(heading)>.20f))return {};
      if(tick%2==0){
        if(footprint(map,pose,.075f)>.5f || gym_front_blocked(map,pose,.045f))return {};
        if(distance<=stop && !observed_front(map,pose.x,pose.y,pose.yaw,stamp))return {};
        if(tick%10==0 && !stopping_arc_clear(map,pose))return {};
        if(distance>=stop+.12f)return stopping_arc_clear(map,pose)?first:Control{};
      }
      const float correction=i+1<count?clamp(.8f*heading-1.9f*cross,-.12f,.12f):0.f;
      // Continue the clearance preview past the final sample with
      // the wheel centred. Holding full lock beyond the measured exit
      // predicts another turn and can reject an otherwise clear handoff.
      const float wheel=i+1==count && !inside && !outside_lane?0.f:ref.wheel;
      const Control u{clamp(wheel+correction,-.4f,.4f),pace(along(pose),speed)};
      if(tick==0)first=u;
      state=physics_step(state,u,Vehicle{});distance+=.01f*pose.v;
    }
    return {};
  }

  // When the first obstacle is displaced toward the outside, try a
  // shorter inside arc. Keep a verified trajectory only if it passes the
  // entire box and can stop along the exit before unwinding the wheel.
  // inside_turn 함수는 KN_Yeon 담당 (Git 이력 기준)
  Control inside_turn(const DynamicState& initial,const Memory& map,double stamp,float limit){
    std::array<Sample,360> trial;
    float tried=INFINITY;
    for(float pace:{2.85f,2.55f,2.15f}){
      const float speed=fminf(pace,limit);
      if(speed>=tried)continue;
      tried=speed;
      const float stop=stopping_distance(fmaxf(initial.z[3],speed),brake);
      float best=INFINITY;
      for(float lock:{.40f,.36f,.32f})for(float change:{-.35f,-.20f,-.10f,.05f}){
        for(float exit:{-.10f,-.20f,.0f}){
          auto state=initial;
          bool unwind=false;
          float distance=0,reserve=1.f;
          for(int tick=0;tick<185;++tick){
            const auto pose=basic(state);
            const float x=along(pose),y=lateral(pose),h=sign*wrap(pose.yaw-angle);
            if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(h) ||
               distance>4.5f || h>1.45f || h< -2.35f)break;
            if(tick%2==0){
              reserve=fminf(reserve,gap(-x,-y,cosf(h),sinf(h)));
              if(reserve<.02f || (fabsf(x)<.30f && y<.36f))break;
              if(footprint(map,pose,.075f)>.5f || gym_front_blocked(map,pose,.045f))break;
              if(distance<=stop && !observed_front(map,pose.x,pose.y,pose.yaw,stamp))break;
              if(tick%14==0 && !stopping_arc_clear(map,pose))break;
              if(x>.66f && distance>stop+.025f){
                if(fabsf(h)>.48f || y<.32f || y>.94f || !stopping_arc_clear(map,pose))break;
                const float score=fabsf(y-.62f)+fabsf(h)-1.5f*fminf(reserve,.12f);
                if(score<best){
                  best=score;count=tick;
                  std::copy_n(trial.begin(),tick,route.begin());
                }
                break;
              }
            }
            unwind=unwind || h>=change;
            const float wheel=sign*(unwind?exit:lock);
            trial[tick]={pose,wheel};
            state=physics_step(state,{wheel,speed},Vehicle{});
            distance+=.01f*pose.v;
          }
        }
      }
      if(std::isfinite(best)){
        planned_speed=speed;
        return {route[0].wheel,speed};
      }
    }
    return {};
  }

  // A wider pair on the approach can still force a switch. Compare
  // opposing wall restrictions, including the inner wall just past the
  // second box. Neither an isolated bend nor a stale box is enough.
  // before_bend 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool before_bend(const Frame& f,const MeasuredBlock& a,const MeasuredBlock& b,double stamp){
    const float spacing=b.ahead-a.ahead;
    if(!b.fresh || spacing<1.33f || spacing>1.75f || a.ahead>2.25f ||
       fabsf(wrap(a.yaw-b.yaw))>.60f)return false;
    const int first=int(std::lround(a.ahead/f.spacing));
    const int second=int(std::lround(b.ahead/f.spacing));
    const int end=second+int(ceilf(1.35f/f.spacing));
    if(first<=0 || end>=points)return false;
    const float turn=wrap(f.ref[end].yaw-b.yaw);
    if(fabsf(turn)<.77f || fabsf(turn)>1.95f)return false;
    const float side=-copysignf(1.f,turn);
    const auto& p=f.ref[first];const auto& q=f.ref[second];
    const float room=(side>0?p.wall_hi:-p.wall_lo)-side*a.lateral;
    const float alternate=(side>0?q.wall_hi:-q.wall_lo)-side*b.lateral;
    float corner=INFINITY;
    for(int i=second;i<=end;++i)
      corner=fminf(corner,(side>0?-f.ref[i].wall_lo:f.ref[i].wall_hi)+side*b.lateral);
    if(room>.70f || alternate<.95f || corner>.67f)return false;
    const float dx=b.box.x-a.box.x,dy=b.box.y-a.box.y,d=hypotf(dx,dy);
    if(d<1.33f || d>1.75f || fabsf(wrap(atan2f(dy,dx)-b.yaw))>.52f)return false;
    mx=.5f*(a.box.x+b.box.x);my=.5f*(a.box.y+b.box.y);
    tx=dx/d;ty=dy/d;angle=atan2f(ty,tx);half=.5f*d;
    sign=side;radius=.707107f*fmaxf(a.box.size,b.box.size);
    entry_room=0;
    inside=inner_option=refit=approach_only=false;
    acquired=stamp;updated=-1;prior=Move{};count=0;
    return true;
  }

  // When both faces have resolved toward the inside, a continuous
  // outside lane may be faster and avoid a late steering reversal.
  // Its full measured clearance and the stopping arcs are rechecked
  // before it can replace a previously accepted crossing.
  // offer_outside 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool offer_outside(const Frame& f,const MeasuredBlock& a,const MeasuredBlock& b,double stamp){
    if(!a.fresh || !b.fresh || a.ahead<.22f || a.ahead>1.18f || !(f.spacing>0))return false;
    const int j=int(std::lround(b.ahead/f.spacing));
    if(j<=0 || j>=points)return false;
    const float side=copysignf(1.f,b.lateral);
    const float dx=b.box.x-a.box.x,dy=b.box.y-a.box.y,d=hypotf(dx,dy);
    if(d<.86f || d>1.34f || side*a.lateral<.025f || side*b.lateral<.13f ||
       fabsf(wrap(atan2f(dy,dx)-b.yaw))>.46f)return false;
    const auto& r=f.ref[j];
    if((side>0?-r.wall_lo:r.wall_hi)+side*b.lateral<.685f)return false;
    for(int i=j;i<=std::min(points-1,j+int(ceilf(.45f/f.spacing)));++i)
      if((side>0?-f.ref[i].wall_lo:f.ref[i].wall_hi)+side*b.lateral<.62f)return false;
    const float y=side*(dx*(f.car.y-a.box.y)-dy*(f.car.x-a.box.x))/d;
    if(y>-.30f || y< -1.f || fabsf(wrap(f.car.yaw-atan2f(dy,dx)))>1.08f)return false;
    outer_first=a.box;outer_second=b.box;outer_side=side;outer_stamp=stamp;
    return true;
  }

  // outside_turn 함수는 KN_Yeon 담당 (Git 이력 기준)
  Control outside_turn(const DynamicState& initial,const Memory& map,double stamp,float limit){
    std::array<Sample,230> trial;
    float best=INFINITY;
    for(float pace:{2.8f,2.35f}){
      const float speed=fminf(limit,pace);
      const float stop=stopping_distance(fmaxf(initial.z[3],speed),6.f);
      for(float width:{.49f,.53f,.58f})for(float reach:{.40f,.53f,.66f,.82f}){
        auto state=initial;
        float distance=0,reserve=1.f;
        for(int tick=0;tick<int(trial.size());++tick){
          const auto p=basic(state);
          const float x=along(p),y=lateral(p),h=sign*wrap(p.yaw-angle);
          if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(h) ||
             fabsf(h)>1.15f || y>-.26f || y< -1.13f || distance>3.6f)break;
          const float c=cosf(h),s=sinf(h);
          if(tick%2==0){
            reserve=fminf(reserve,fminf(gap(-half-x,-y,c,s),gap(half-x,-y,c,s)));
            if(reserve<.038f || footprint(map,p,.085f)>.5f || gym_front_blocked(map,p,.055f))break;
            if(distance<=stop && !observed_front(map,p.x,p.y,p.yaw,stamp))break;
            if(tick%14==0 && !stopping_arc_clear(map,p))break;
            if(x>=half+.58f && distance>=stop+.08f){
              if(h<-.85f || h>.12f || y>-.42f || !stopping_arc_clear(map,p))break;
              const float score=fabsf(h+.28f)-2.f*fminf(.16f,reserve)+.25f*fabsf(y+.63f);
              if(score<best){
                best=score;count=tick;
                std::copy_n(trial.begin(),tick,route.begin());
              }
              break;
            }
          }
          const float extension=fmaxf(0.f,x+reach-half);
          const float dy=-width-y-.25f*extension*extension;
          const float wheel=sign*clamp(atan2f(.6604f*(c*dy-s*reach),reach*reach+dy*dy),-.40f,.40f);
          trial[tick]={p,wheel};
          state=physics_step(state,{wheel,speed},Vehicle{});
          distance+=.01f*p.v;
        }
      }
      if(std::isfinite(best)){
        planned_speed=speed;
        return {route[0].wheel,speed};
      }
    }
    return {};
  }
 public:
  // awaiting_exit 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool awaiting_exit(double stamp)const{
    return approach_only && updated>=0 && stamp>=updated &&
           stamp-updated<.16 && stamp-acquired<3.5;
  }

  // observe 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool observe(const Frame& f,const std::vector<MeasuredBlock>& boxes,double stamp){
    const bool tracking=updated>=0 && stamp>=updated && stamp-updated<.16 && stamp-acquired<3.5;
    const MeasuredBlock *a=nullptr,*b=nullptr;
    for(const auto& box:boxes){
      if(box.ahead<-.35f)continue;
      if(!a || box.ahead<a->ahead){b=a;a=&box;}
      else if(!b || box.ahead<b->ahead)b=&box;
    }
    outer_stamp=-1;
    if(tracking && (inside || outside_lane))return true;
    if(!tracking)outside_lane=false;
    if(a && b && offer_outside(f,*a,*b,stamp))return true;
    if(tracking && !approach_only){
      // A partly visible face may shift once the first obstacle no
      // longer hides it. Match both endpoints before moving the chord.
      // Finish the reversal in its original frame once committed.
      if(along(f.car)>-half-.32f)return true;
      const MeasuredBlock *a=nullptr,*b=nullptr;
      float ar=.34f,br=.38f;
      for(const auto& q:boxes){
        if(!q.fresh)continue;
        const float r=hypotf(q.box.x-mx+tx*half,q.box.y-my+ty*half);
        const float s=hypotf(q.box.x-mx-tx*half,q.box.y-my-ty*half);
        if(r<ar){a=&q;ar=r;}
        if(s<br){b=&q;br=s;}
      }
      if(a && b && fmaxf(ar,br)>.06f){
        const float dx=b->box.x-a->box.x,dy=b->box.y-a->box.y;
        const float d=hypotf(dx,dy);
        if((half>.67f?d>=1.33f && d<=1.75f:d>=.86f && d<=1.34f) && dx*tx+dy*ty>.9f*d){
          mx=.5f*(a->box.x+b->box.x);my=.5f*(a->box.y+b->box.y);
          tx=dx/d;ty=dy/d;angle=atan2f(ty,tx);half=.5f*d;
          refit=true;
        }
      }
      return true;
    }
    // The far face may emerge after the car has turned far enough that
    // the original bend-entry test no longer holds. Match the near face
    // to the live approach before replacing its provisional exit.
    if(tracking && approach_only && a && b && a->fresh && b->fresh &&
       (a->ahead<.78f || fabsf(wrap(a->yaw-f.ref[0].yaw))<.70f ||
        sign*wrap(a->yaw-f.car.yaw)<.60f) &&
       a->ahead>.32f && b->ahead-a->ahead>=.72f && along(f.car)<-half-.10f &&
       hypotf(a->box.x-mx+tx*half,a->box.y-my+ty*half)<.20f){
      const float dx=b->box.x-a->box.x,dy=b->box.y-a->box.y;
      const float length=hypotf(dx,dy);
      if(length>=.86f && length<=1.34f && dx*tx+dy*ty>.88f*length &&
         fabsf(wrap(atan2f(dy,dx)-b->yaw))<.56f){
        mx=.5f*(a->box.x+b->box.x);my=.5f*(a->box.y+b->box.y);
        tx=dx/length;ty=dy/length;half=.5f*length;angle=atan2f(ty,tx);
        radius=.707107f*fmaxf(a->box.size,b->box.size);
        approach_only=false;inner_option=false;refit=true;
        return true;
      }
    }
    if(!a || !a->fresh || a->ahead<.78f || a->ahead>2.85f || !(f.spacing>0))return false;
    if(tracking && !b)return true;
    if(!tracking && b && before_bend(f,*a,*b,stamp))return true;
    const float turn=wrap(a->yaw-f.ref[0].yaw);
    const float side=copysignf(1.f,turn);
    if(fabsf(turn)<.70f || fabsf(turn)>2.35f || side*wrap(a->yaw-f.car.yaw)<.60f)return false;
    if(b && (!b->fresh || b->ahead-a->ahead<.72f))return false;
    const int first=int(std::lround(a->ahead/f.spacing));
    if(first<=0 || first>=points)return false;
    // A wall can flare out before the obstacle. Compare the clearance
    // under the length of the vehicle with that on the far side of the
    // exit. A narrow approach alone need not force a side change.
    float near=INFINITY,far=INFINITY;
    for(int i=std::max(0,first-int(ceilf(.66f/f.spacing)));i<=first;++i)
      near=fminf(near,(side>0?f.ref[i].wall_hi:-f.ref[i].wall_lo)-side*a->lateral);
    for(int i=first;i<=std::min(points-1,first+int(ceilf(1.4f/f.spacing)));++i)
      far=fminf(far,side>0?-f.ref[i].wall_lo:f.ref[i].wall_hi);
    const float inner_wall=side>0?f.ref[first].wall_hi:-f.ref[first].wall_lo;
    // A near-centre return may wobble either side of zero on the
    // first scan. Reserve the outward approach across that uncertainty.
    const bool pinched=(near<.67f && inner_wall<.86f && far<.70f) ||
      (near<=.74f && inner_wall<1.15f && far<.65f && side*a->lateral>=-.11f);
    const bool opening=!pinched && near>.70f && far<.72f;
    const bool displaced=!pinched && side*a->lateral<-.05f && (!b || b->ahead-a->ahead>1.32f);
    if(!tracking && a->ahead>1.35f && (displaced || opening) && f.brake>0){
      inside=true;approach_only=false;inner_option=false;
      mx=a->box.x;my=a->box.y;angle=a->yaw;tx=cosf(angle);ty=sinf(angle);sign=side;
      radius=.707107f*a->box.size;half=0;brake=f.brake;
      acquired=stamp;updated=-1;count=0;prior=Move{};
      return true;
    }
    if(opening || (b && b->ahead-a->ahead>1.32f))return false;
    // On a blind exit, reserve space to return to the centre line
    // before the outside wall narrows. This clearance target stays
    // local to the approach and never creates a map observation.
    const bool setup=!b;
    MeasuredBlock exit{};
    if(setup){
      const int i=int(std::lround((a->ahead+1.f)/f.spacing));
      if(i>=points || a->ahead<1.35f || (!pinched && side*a->lateral<.015f))return false;
      const auto& row=f.ref[i];
      exit.box={row.x,row.y,a->box.size};exit.ahead=a->ahead+1.f;exit.yaw=row.yaw;
      b=&exit;
    }
    const float dx=b->box.x-a->box.x,dy=b->box.y-a->box.y;
    const float length=hypotf(dx,dy);
    if(length<.86f || length>1.34f || fabsf(wrap(atan2f(dy,dx)-b->yaw))>.56f)return false;
    // Far across the chord, its longitudinal projection can already
    // look short. Wait until the turn-in fits within the steering search
    // instead of braking early on a single distant face.
    const float normal=(dx*(f.car.y-a->box.y)-dy*(f.car.x-a->box.x))/length;
    const float allowance=pinched?clamp(-side*a->lateral,0.f,.10f):0.f;
    if(setup && fabsf(normal)>1.55f+allowance)return false;
    const int second=int(std::lround(b->ahead/f.spacing));
    if(second>=points)return false;
    float inner=INFINITY,outer=INFINITY;
    for(int i=std::max(0,first-int(ceilf(1.4f/f.spacing)));i<=first;++i)
      inner=fminf(inner,(side>0?f.ref[i].wall_hi:-f.ref[i].wall_lo)-side*a->lateral);
    for(int i=second;i<=std::min(points-1,second+int(ceilf(.45f/f.spacing)));++i)
      outer=fminf(outer,(side>0?-f.ref[i].wall_lo:f.ref[i].wall_hi)+side*b->lateral);
    const float outside=(side>0?-f.ref[second].wall_lo:f.ref[second].wall_hi)+side*b->lateral;
    if(!tracking && outside>.86f && outer>.60f)return false;
    if(inner>(setup?(pinched?.67f:.44f):.86f) || outer>(setup?(pinched?.70f:.60f):.80f))return false;
    // On the first glimpse of the far obstacle try a fresh crossing,
    // but retain the verified approach for feedback until a new one fits.
    refit=tracking && approach_only && !setup;
    inside=false;approach_only=setup;
    mx=.5f*(a->box.x+b->box.x);my=.5f*(a->box.y+b->box.y);
    tx=dx/length;ty=dy/length;angle=atan2f(ty,tx);
    sign=side;radius=.707107f*fmaxf(a->box.size,b->box.size);half=.5f*length;
    if(!tracking || refit){
      if(!tracking){acquired=stamp;updated=-1;prior=Move{};count=0;}
      // A return just outside the centre can leave a full inside lane
      // even when the exit is occluded. The inside rollout still has to
      // clear the measured face, the wall and its entire braking arc.
      const bool wide_inside=side*a->lateral<-.04f && near>.47f && inner_wall>.90f &&
                             f.car.v<4.f && side*f.car.steer>.18f;
      // A later scan can reveal the inside braking arc that the first
      // return left occluded. Retest once before committing to the gap.
      const bool reopening=refit && side*a->lateral<-.02f && side*f.car.steer>.10f;
      inner_option=(refit?reopening:(!setup || wide_inside)) && f.brake>0 && inner_wall>.88f && near>.44f &&
        a->ahead>1.85f && far<.65f && fabsf(turn)>1.20f;
      // A face displaced toward the outside at a narrow apex needs
      // extra room to unwind between the two obstacles. Estimate this
      // once from the entry widths, before the second face is complete.
      if(!tracking)entry_room=clamp(.04f-side*a->lateral,0.f,.14f)*
                 clamp((1.f-inner_wall)/.18f,0.f,1.f);
      entry_heading=a->yaw;
      inward=clamp(.10f-side*a->lateral,0.f,.12f);
      brake=f.brake;
    }
    return true;
  }

  // follow 함수는 KN_Yeon 담당 (Git 이력 기준)
  Control follow(const State& car,const Memory& map,double stamp,float slip,Control previous,float limit){
    speed_limit=limit;
    const bool adjacent=updated>=0 && stamp>updated && stamp-updated<=.015;
    const DynamicState initial{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},
                               {previous.steer,adjacent?queued:previous.steer}};
    if(outer_stamp>=0 && stamp>=outer_stamp && stamp-outer_stamp<.08 &&
       car.v>=.65f && car.v<=3.3f && limit>=1.8f){
      outer_stamp=-1;
      Chicane trial=*this;
      const auto& a=outer_first;const auto& b=outer_second;
      const float dx=b.x-a.x,dy=b.y-a.y,d=hypotf(dx,dy);
      trial.mx=.5f*(a.x+b.x);trial.my=.5f*(a.y+b.y);
      trial.tx=dx/d;trial.ty=dy/d;trial.angle=atan2f(dy,dx);
      trial.half=.5f*d;trial.sign=outer_side;trial.radius=.707107f*fmaxf(a.size,b.size);
      trial.outside_lane=true;trial.inner_option=trial.inside=trial.approach_only=trial.refit=false;
      auto u=trial.outside_turn(initial,map,stamp,limit);
      if(u.speed>0){
        trial.updated=trial.acquired=stamp;trial.queued=previous.steer;
        *this=trial;
        return u;
      }
    }
    if(acquired<0 || stamp<acquired || stamp-acquired>3.5 ||
       (updated<0 && stamp-acquired>.12) || car.v<.65f || car.v>4.45f || limit<1.45f)
      return {};
    const float x=along(car);
    if(x>(inside?.32f:half+.18f) || x< -3.5f)return {};
    // A transverse entry projects very little distance onto the chord.
    // Keep preparing while the car is still far from the measured face
    // and heading across it. Never continue a blind return at the box.
    const bool transverse=half>0 && x< -half && lateral(car)>.85f &&
                          relative_heading(car.yaw)<-1.15f;
    if(approach_only && x> -half-.52f && !transverse)return {};

    const bool warm=updated>=0 && stamp>=updated && stamp-updated<.12;
    const bool revised=refit;
    refit=false;
    // Test a one-sided route first while the inside of the apex is
    // reachable. Use the measured wall opening and a conservative
    // allowance for the partially hidden first face. A failed trial
    // leaves the entire crossing available on this same control tick.
    if(inner_option && (!warm || revised)){
      inner_option=false;
      Chicane trial=*this;
      trial.inside=true;trial.approach_only=false;
      trial.angle=entry_heading;trial.tx=cosf(entry_heading);trial.ty=sinf(entry_heading);
      trial.mx=mx-tx*half-sign*trial.ty*inward;
      trial.my=my-ty*half+sign*trial.tx*inward;
      trial.half=0;
      auto u=trial.inside_turn(initial,map,stamp,limit);
      if(u.speed>0){
        trial.updated=stamp;trial.queued=previous.steer;
        *this=trial;
        return u;
      }
    }
    if(outside_lane){
      auto u=warm && count>1?track(initial,map,stamp,fminf(planned_speed,limit)):Control{};
      if(!u.speed && x<.22f)u=outside_turn(initial,map,stamp,limit);
      if(u.speed>0){updated=stamp;queued=previous.steer;}
      return u;
    }
    if(inside){
      auto u=warm && count>1?track(initial,map,stamp,fminf(planned_speed,limit)):Control{};
      if(!u.speed && warm && count>1 && planned_speed>1.8f)
        u=track(initial,map,stamp,fminf(1.70f,limit));
      if(!u.speed && x<-.62f)u=inside_turn(initial,map,stamp,limit);
      if(u.speed>0){updated=stamp;queued=previous.steer;}
      return u;
    }
    Move base=prior;
    if(warm)base.hold=fmaxf(0.f,base.hold-hypotf(car.x-last.x,car.y-last.y));
    if(warm && count>1 && x< -half && std::isfinite(simulate(initial,base,fminf(planned_speed,limit),&map,stamp))){
      prior=base;last=car;updated=stamp;queued=previous.steer;
      return {sign*base.wheel(x,0),pace(x,fminf(planned_speed,limit))};
    }
    const auto feedback=[&]()->Control{
      if(!warm || count<=1)return {};
      auto u=track(initial,map,stamp,fminf(planned_speed,limit));
      if(!u.speed && planned_speed>1.8f)u=track(initial,map,stamp,fminf(1.70f,limit));
      if(u.speed>0){
        last=car;prior=base;updated=stamp;queued=previous.steer;
      }
      return u;
    };
    // If the chord moved, first look for a complete new crossing.
    // Feedback must still pass a live stopping check if search fails.
    if(!revised){
      const auto u=feedback();
      if(u.speed>0)return u;
    }
    // No candidate can pass the first checkpoint of the live rollout
    // if the current pose is already blocked.
    if(!stopping_arc_clear(map,car) || !observed_front(map,car.x,car.y,car.yaw,stamp) ||
       footprint(map,car,.075f)>.5f || gym_front_blocked(map,car,.045f))return {};
    auto choose=[&](float speed)->Control{
      auto apply=[&](const Move& move){
        remember(initial,move,speed);
        prior=move;last=car;updated=stamp;queued=previous.steer;planned_speed=speed;
        return Control{sign*move.wheel(x,0),pace(x,speed)};
      };
      auto clear=[&](const Move& move){
        if(!std::isfinite(simulate(initial,move,speed,&map,stamp)))return false;
        // Only one face is known. An outward hook across the entry can
        // exhaust the turning circle before the opposite wall. Require
        // space for a late wheel reversal across one control interval.
        // Reversing an already turned wheel also costs steering time
        // at low speed. Preserve the setup when already steering out.
        const bool reversing=sign*car.steer>.08f;
        if(approach_only && transverse && !warm && (car.v>2.8f || reversing) &&
           move.lead<0 && move.hold>0){
          Move late=move;
          late.hold+=.025f*fmaxf(car.v,speed);
          if(!std::isfinite(simulate(initial,late,speed,&map,stamp)))return false;
        }
        return true;
      };
      if(warm && clear(base))return apply(base);
      std::array<Move,480> options;
      int n=0;
      auto add=[&](Move m,Prefix* prefix=nullptr){
        m.score=simulate(initial,m,speed,nullptr,stamp,prefix);
        if(std::isfinite(m.score) && n<int(options.size()))options[n++]=m;
      };
      if(warm){
        for(float change:{-.04f,-.085f,-.12f,-.16f,-.20f}){
          for(float lock:{.40f,.36f,.31f,.25f,.16f}){
            add({base.lead,base.hold,lock,change});
            if(base.hold>0)add({base.lead,fmaxf(0.f,base.hold-.07f),lock,change});
          }
        }
      }
      if(x<-.35f){
        // Resolve smaller changes in the long approach angle. Short
        // entries need the whole steering range to get across in time.
        std::array<Prefix,18> progress{};
        if(approach_only && inward<=.06f && !warm && x< -1.8f){
          // A small steering difference over a long blind entry can cost
          // the full clearance of the rear axle at the second obstacle.
          for(int k=1;k<=13;++k){
            const float hold=.13f*k;
            for(int j=0;j<17;++j){
              const float lead=.04f*(j-8);
              add({lead,hold,.40f,-.12f},&progress[j]);
              add({lead,hold,.34f,-.12f},&progress[j]);
            }
          }
        }else if(x< -1.8f){
          for(float hold:{.18f,.36f,.54f,.72f,.90f,1.08f,1.26f,1.44f,1.62f}){
            int j=0;
            for(float lead:{-.32f,-.20f,-.12f,-.08f,-.04f,0.f,.04f,.08f,.12f,.16f,.20f,.24f}){
              add({lead,hold,.40f,-.12f},&progress[j]);
              add({lead,hold,hold>.80f?.32f:.36f,-.12f},&progress[j]);
              ++j;
            }
          }
        }else{
          for(int k=1;k<=8;++k)for(int j=-5;j<=5;++j)
            for(float lock:{.40f,.36f})add({.08f*j,.2f*k,lock,-.12f},&progress[j+5]);
        }
      }
      std::sort(options.begin(),options.begin()+n,[](auto a,auto b){return a.score<b.score;});
      for(int i=0;i<std::min(14,n);++i)
        if(clear(options[i]))return apply(options[i]);
      // A coarse candidate can fit the pair but clip a wall during
      // braking. Refine just its turn-in distance, then check the full
      // trajectory and all braking arcs again.
      if(x< -1.f){
        for(int i=0;i<std::min(7,n);++i){
          for(float step:{-.035f,.035f,-.075f,.075f}){
            auto a=options[i];
            a.hold=fmaxf(0.f,a.hold+step);
            if(std::isfinite(simulate(initial,a,speed,nullptr,stamp)) && clear(a))return apply(a);
          }
        }
      }
      // For a transverse reveal the first return can move by nearly
      // a full scan while steering reverses. Refine the turn-in and
      // use a later switch only when the ordinary samples all miss.
      if(transverse && !approach_only && !warm && x> -1.8f){
        std::array<Prefix,9> progress{};
        for(int i=0;i<9;++i){
          for(int j=5;j<=17;++j){
            Move m{-.40f+.04f*i,.05f*j,.40f,-.04f};
            m.score=simulate(initial,m,speed,nullptr,stamp,&progress[i]);
            if(std::isfinite(m.score) && clear(m))return apply(m);
          }
        }
      }
      return {};
    };
    // Try the previous solution before changing speed. Both options
    // undergo the same swept-body, stopping and visibility checks.
    const float fast=approach_only || car.v>3.85f || entry_room>.075f?2.15f:2.55f;
    const float first=revised?fminf(2.15f,planned_speed):warm?planned_speed:fast;
    const float other=first>1.8f?1.77f:fast;
    auto u=choose(fminf(first,limit));
    if(!u.speed && limit>1.70f)u=choose(fminf(other,limit));
    if(!u.speed && revised)u=feedback();
    // If a late return invalidates the faster braking arcs, recheck
    // the same steering path under actual deceleration. First give any
    // complete replanned path the chance to clear the new obstacle.
    if(!u.speed && warm && count>1 && !approach_only && x<-.22f && x> -1.78f){
      for(float cap:{1.55f,1.30f}){
        u=track(initial,map,stamp,fminf(cap,limit));
        if(u.speed>0){
          last=car;prior=base;updated=stamp;queued=previous.steer;
          break;
        }
      }
    }
    return u;
  }
};
}
