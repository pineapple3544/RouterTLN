#pragma once
#include "el/passage_field.hpp"

namespace el::scenario {
constexpr int pair_candidate=candidates+2;

namespace pair_passage {
struct Crossing {int end=0;float fraction=0,lateral=0,yaw=0;};
// crossing 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Crossing crossing(const Path& path,float x,float y,float yaw){
  const float tx=cosf(yaw),ty=sinf(yaw);
  float before=(path.p[0].x-x)*tx+(path.p[0].y-y)*ty;
  for(int j=1;j<points;++j){
    const auto& p=path.p[j-1];const auto& q=path.p[j];
    const float after=(q.x-x)*tx+(q.y-y)*ty;
    if(before<=0 && after>=0 && after>before && fabsf(wrap(q.yaw-yaw))<1.f){
      const float f=-before/(after-before);
      return {j,f,(p.y+f*(q.y-p.y)-y)*tx-(p.x+f*(q.x-p.x)-x)*ty,p.yaw+f*wrap(q.yaw-p.yaw)};
    }
    before=after;
  }
  return {};
}
// box_gap 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float box_gap(const PathPoint& p,const Obstacle& box){
  const float dx=box.x-p.x,dy=box.y-p.y,c=cosf(p.yaw),s=sinf(p.yaw);
  return hypotf(fmaxf(0.f,fabsf(c*dx+s*dy)-.29f),fmaxf(0.f,fabsf(c*dy-s*dx)-.1016f))-.707107f*box.size;
}
struct Score {float time=0,grid=INFINITY,box[2]={INFINITY,INFINITY};};
// measure 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Score measure(const Path& path,const Crossing& finish,const Frame& frame,
                     const PassageField& field,const MeasuredBlock* const pair[2]){
  Score score;
  float speed=fmaxf(0.f,frame.car.v);
  for(int j=1;j<=finish.end;++j){
    const auto& a=path.p[j-1];const auto& b=path.p[j];
    const float fraction=j==finish.end?finish.fraction:1.f;
    const float ds=fraction*(b.s-a.s);
    const float cap=fminf(3.25f,a.speed+fraction*(b.speed-a.speed));
    const float next=clamp(cap,sqrtf(fmaxf(0.f,speed*speed-2*frame.brake*ds)),
                               sqrtf(speed*speed+2*frame.accel*ds));
    score.time+=2*ds/fmaxf(.1f,speed+next);speed=next;
    for(int sub=0;sub<=2;++sub){
      const float f=fraction*.5f*sub;
      PathPoint p;p.x=a.x+f*(b.x-a.x);p.y=a.y+f*(b.y-a.y);p.yaw=a.yaw+f*wrap(b.yaw-a.yaw);
      for(int k=0;k<2;++k)score.box[k]=fminf(score.box[k],box_gap(p,pair[k]->box));
      const float c=cosf(p.yaw),s=sinf(p.yaw);
      for(float dx:{-.29f,0.f,.29f})
        for(float dy:{-.1016f,.1016f})
          score.grid=fminf(score.grid,field.clearance(p.x+dx*c-dy*s,p.y+dx*s+dy*c));
    }
  }
  return score;
}
// Interpolate between poses, expanding the tested rectangle by the maximum
// motion to the nearest sample. The front edge must remain in observed space
// through the comparison section and the initial delayed stopping distance.
// verified 함수는 KN_Yeon 담당 (Git 이력 기준)
inline bool verified(const Path& path,MapView map,const Crossing& finish,float stop,float reserve,bool see_exit=true){
  const auto& a=path.p[finish.end-1];const auto& b=path.p[finish.end];
  const float needed=see_exit?fmaxf(stop,a.s+finish.fraction*(b.s-a.s)):stop;
  if(path.p[points-1].s<needed)return false;
  for(int j=1;j<points;++j){
    const auto& prev=path.p[j-1];const auto& next=path.p[j];
    const float ds=next.s-prev.s,turn=wrap(next.yaw-prev.yaw);
    const int count=std::max(1,int(ceilf((ds+.45f*fabsf(turn))/map.resolution)));
    for(int sub=0;sub<=count;++sub){
      const float f=float(sub)/count;
      PathPoint p;p.x=prev.x+f*(next.x-prev.x);p.y=prev.y+f*(next.y-prev.y);p.yaw=prev.yaw+f*turn;
      const float c=cosf(p.yaw),s=sinf(p.yaw),along=prev.s+f*ds;
      const float pad=.07f+reserve*fminf(1.f,along/.65f)+.5f*(ds+.45f*fabsf(turn))/count;
      if(collision(map,{},p,pad))return false;
      p.x+=.13f*c;p.y+=.13f*s;
      if(collision(map,{},p,pad-.025f))return false;
      if(along<=needed){
        const int width=std::max(1,int(ceilf(.2032f/map.resolution)));
        for(int l=0;l<=width;++l){
          const float offset=.2032f*l/width-.1016f;
          if(map.cell(p.x+.29f*c-offset*s,p.y+.29f*s+offset*c)!=Free)return false;
        }
      }
    }
  }
  return true;
}
// smooth 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float smooth(float t){t=clamp(t,0.f,1.f);return t*t*(3.f-2.f*t);}
} // namespace pair_passage

// select_pair_passage 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Path select_pair_passage(const Frame& frame,MapView map,const PassageField& field,
                                const std::vector<MeasuredBlock>& blocks,const Path& nominal){
  using namespace pair_passage;
  if(blocks.size()<2 || nominal.candidate!=candidates+1)return nominal;
  // Use adjacent measured boxes in course order. A stale or intervening box
  // cannot be skipped to manufacture a more favourable pair.
  const MeasuredBlock* first=nullptr;const MeasuredBlock* second=nullptr;
  for(const auto& block:blocks){
    if(block.ahead<.25f && (!first || block.ahead>first->ahead))first=&block;
    if(block.ahead>=.25f && (!second || block.ahead<second->ahead))second=&block;
  }
  if(!first){
    first=second;second=nullptr;
    for(const auto& block:blocks)
      if(first && block.ahead>first->ahead && (!second || block.ahead<second->ahead))second=&block;
  }
  if(!first || !second || !second->fresh || first->ahead>2.f || second->ahead-first->ahead<.65f ||
     second->ahead-first->ahead>4.6f)return nominal;
  const int goal=int(ceilf((second->ahead+1.25f)/frame.spacing));
  if(goal>=points)return nominal;
  const auto& end=frame.ref[goal];
  const auto finish=crossing(nominal,end.x,end.y,end.yaw);
  if(!finish.end)return nominal;
  const auto entry=crossing(nominal,first->box.x,first->box.y,first->yaw);
  const float offset=entry.end?entry.lateral:frame.offset-first->lateral;
  const int side=first->side?first->side:(fabsf(offset)>.28f?(offset>0?1:-1):0);
  if(!side || (!entry.end && !first->side) || (!entry.end && first->ahead>.25f) || (entry.end && side*offset<.28f))return nominal;
  const MeasuredBlock* pair[]={first,second};
  const auto base=measure(nominal,finish,frame,field,pair);
  Frame guided=frame;guided.have_guide=true;
  const float stop=.12f+.20f*frame.car.v+frame.car.v*frame.car.v/(2*frame.brake);
  Path best=nominal;float best_time=base.time-.025f;
  // Anchor departure to the side already in use. Vary the clearance at the
  // second obstacle, then rejoin the nominal path beyond its rear face.
  for(float extra:{.18f,.28f,.38f}){
    const float target=.707107f*second->box.size+.1016f+extra;
    for(int j=0;j<points;++j){
      const auto& r=frame.ref[j];const float station=j*frame.spacing;
      const float between=smooth((station-first->ahead)/(second->ahead-first->ahead));
      const float initial=first->lateral+side*fmaxf(.707107f*first->box.size+.28f,side*offset);
      const float held=initial+between*(second->lateral+side*target-initial);
      const float enter=smooth((station-first->ahead+1.25f)/1.0f);
      const float leave=smooth((station-second->ahead-.25f)/1.35f);
      const auto ref=crossing(nominal,r.x,r.y,r.yaw);
      const float original=ref.end?ref.lateral:(j==0?frame.offset:guided.guide[j-1]);
      guided.guide[j]=clamp(original+enter*(1.f-leave)*(held-original),r.lo,r.hi);
    }
    Path trial;
    const int delay=std::max(1,int(ceilf(.02f*frame.car.v/frame.spacing)));
    if(evaluate(guided,map,{},2*lattice_candidates,trial,nullptr,nullptr,delay)>=invalid_cost)continue;
    const auto exit=crossing(trial,end.x,end.y,end.yaw);
    const auto pass=crossing(trial,second->box.x,second->box.y,second->yaw);
    const auto start=crossing(trial,first->box.x,first->box.y,first->yaw);
    if(!exit.end || !pass.end || side*pass.lateral<.707107f*second->box.size+.1016f ||
       (entry.end && (!start.end || side*start.lateral<.28f)) ||
       fabsf(exit.lateral-finish.lateral)>.40f || fabsf(wrap(exit.yaw-finish.yaw))>.35f)continue;
    const auto score=measure(trial,exit,frame,field,pair);
    if(score.time>=best_time || score.grid+.01f<base.grid ||
       score.box[0]<fmaxf(.07f,base.box[0]-.015f) || score.box[1]<fmaxf(.07f,base.box[1]-.015f))continue;
    if(!verified(trial,map,exit,stop,nominal.passage_reserve))continue;
    best_time=score.time;best=trial;best.candidate=pair_candidate;
    best.cost=nominal.cost;best.passage_reserve=nominal.passage_reserve;
  }
  return best;
}
}
