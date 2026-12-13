#pragma once
#include "el/core.hpp"

namespace el::scenario {
struct Width {float lo=0,hi=0;};
// track_widths 함수는 KN_Yeon 담당 (Git 이력 기준)
inline std::vector<Width> track_widths(const Track& t,const Memory& m){
  std::vector<Width> out;out.reserve(t.points.size());
  for(const auto& p:t.points){
    Width w;for(float sign:{-1.f,1.f}){
      float bound=0;
      for(float d=.02f;d<=3.f;d+=.02f){float x=p.x-sign*d*sinf(p.yaw),y=p.y+sign*d*cosf(p.yaw);if(m.static_blocked(x,y))break;bound=d;}
      if(sign<0)w.lo=-bound;else w.hi=bound;
    }out.push_back(w);
  }return out;
}
// Passing on the inside just before a tight corner can leave less
// than a turning radius to clear the next gate. Prefer the outside only
// when that side has space for the vehicle and its tracking reserve.
// setup_bias 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float setup_bias(float turn,float left,float right,float needed){
  const float outside=turn>0?right:left;
  const float room=clamp((outside-needed)/.18f,0.f,1.f);
  const float sharp=clamp((fabsf(turn)-.70f)/.40f,0.f,1.f);
  return -copysignf(2.f*room*sharp,turn);
}

// Reserve tracking room on the approach to a tight inside wall. Derive
// offsets from static cross-sections and signed curvature of the whole track.
// bend_reference 함수는 KN_Yeon 담당 (Git 이력 기준)
inline Track bend_reference(const Track& source,const Memory& map){
  Track target=source;const auto width=track_widths(source,map);
  const auto& w=source.points;const int n=int(w.size());
  if(n<5)return target;
  const float length=w.back().s+hypotf(w.front().x-w.back().x,w.front().y-w.back().y);
  if(!(length>0))return target;
  std::vector<float> shifts(n);
  for(int j=0;j<n;++j){
    // Opposing approaches can overlap at an inflection. Add the two
    // signed envelopes so their intersection cannot change the reference
    // by twice the lateral offset in one map sample.
    float left=0,right=0;
    for(int k=j-18;k<=j+40;++k){
      const int i=(k%n+n)%n,prev=(i+n-2)%n,next=(i+2)%n;
      const float along=std::remainder(w[i].s-w[j].s,length);
      if(along<-.9f || along>3.3f)continue;
      const float curv=wrap(w[next].yaw-w[prev].yaw)/fmaxf(.01f,hypotf(w[next].x-w[prev].x,w[next].y-w[prev].y));
      const float inside=curv>0?width[i].hi:-width[i].lo;
      const float outside=curv>0?-width[i].lo:width[i].hi;
      const float deficit=clamp(.82f-inside,0.f,.42f)*clamp((fabsf(curv)-.45f)/.4f,0.f,1.f);
      const float clear=clamp((outside-inside-.32f)/.45f,0.f,1.f);
      const float b=clamp(1.f-fabsf(along-1.f)/(along>1.f?2.3f:1.9f),0.f,1.f);
      const float shift=-copysignf(deficit*clear*b*b*(3.f-2.f*b),curv);
      left=fmaxf(left,shift);
      right=fminf(right,shift);
    }
    shifts[j]=clamp(left+right,fminf(0.f,width[j].lo+.40f),fmaxf(0.f,width[j].hi-.40f));
  }
  // Smooth the signed shift in arc length before differentiating it.
  // Keep the measured wall bounds even at a discontinuous wall tip.
  constexpr float sigma=.30f;
  for(int j=0;j<n;++j){
    float sum=0,weight=0;
    for(int k=-18;k<=18;++k){
      const int i=((j+k)%n+n)%n;
      const float u=std::remainder(w[i].s-w[j].s,length)/sigma;
      const float kernel=expf(-.5f*u*u);
      sum+=kernel*shifts[i];weight+=kernel;
    }
    const float offset=clamp(sum/weight,fminf(0.f,width[j].lo+.32f),fmaxf(0.f,width[j].hi-.32f));
    auto& r=target.points[j];r.x-=sinf(w[j].yaw)*offset;r.y+=cosf(w[j].yaw)*offset;
  }
  float station=0;
  for(int j=0;j<n;++j){
    auto& r=target.points[j];const auto& a=target.points[(j+n-1)%n];
    const auto& b=target.points[(j+1)%n];
    if(j)station+=hypotf(r.x-a.x,r.y-a.y);
    r.s=station;r.yaw=atan2f(b.y-a.y,b.x-a.x);
  }
  return target;
}
} // namespace el::scenario
