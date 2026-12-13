#pragma once
#include "el/core.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace el::scenario {
// A non-owning view of the very same (possibly noisy) scan used for
// localization. Only the synchronous detection pass can access the samples.
struct BeamView {
  const float* ranges=nullptr;
  int count=0;
  float angle_min=0, increment=0, minimum=0, maximum=0;
  // valid 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool valid(int i) const {
    return i>=0 && i<count && ranges[i]>minimum && ranges[i]<maximum;
  }
};

struct BoxFit {
  float x=0,y=0,yaw=0,size=0,rms=0,pitch=0;
  int samples=0;
  double stamp=0;
  // operator bool 함수는 KN_Yeon 담당 (Git 이력 기준)
  explicit operator bool() const {return size>0;}
};

// Fit a square of UNKNOWN side length to the range discontinuities and
// intervening returns. In the frame bisecting the silhouette, the two
// supporting planes have normals (cos q,sin q) and (sin q,-cos q).
// Both silhouette rays are tangent to corners. This determines the two
// plane offsets in units of side length for any trial orientation. Only
// one scalar (the side) remains to fit by least squares. No size prior.
// fit_silhouette 함수는 KN_Yeon 담당 (Git 이력 기준)
inline BoxFit fit_silhouette(const BeamView& scan,int first,int last){
  const int n=last-first+1;
  if(!scan.ranges || first<1 || last>=scan.count-1 || n<4 || !(scan.increment>0))return {};
  const float half=.5f*n*scan.increment;
  if(!(half>0 && half<.72f))return {}; // already abreast of the object
  constexpr int samples=31;
  std::array<float,samples> cosine{},sine{},range{},model{};
  const int take=std::min(samples,n);
  int used=0;
  for(int j=0;j<take;++j){
    const int i=first+int(std::lround(double(j)*(n-1)/(take-1)));
    if(!scan.valid(i))continue;
    const float t=(i-.5f*(first+last))*scan.increment;
    cosine[used]=cosf(t);sine[used]=sinf(t);range[used]=scan.ranges[i];++used;
  }
  if(used<4 || used*5<4*take)return {};
  BoxFit best;
  float lowest=INFINITY;
  const float center=scan.angle_min+.5f*(first+last)*scan.increment;
  const float cx=cosf(center),cy=sinf(center);
  auto candidate=[&](float turn){
    const float q=fabsf(turn),sign=turn<0?-1.f:1.f;
    const float c=cosf(q),s=sinf(q);
    const float lo=tanf(q-half),hi=tanf(q+half);
    const bool two=q>half;
    const float a=(two?1.f+lo:1.f)/(hi-lo);
    const float b=two?(1.f+hi)*lo/(hi-lo):a*lo;
    float rr=0,dr=0;
    for(int i=0;i<used;++i){
      const float y=sign*sine[i],x=cosine[i];
      const float front=a/(x*c+y*s);
      const float r=two?fmaxf(front,b/(x*s-y*c)):front;
      model[i]=r;rr+=r*r;dr+=r*range[i];
    }
    const float size=dr/rr;
    float error=0;
    for(int i=0;i<used;++i){
      const float diff=range[i]-size*model[i];
      error+=diff*diff;
    }
    if(error>=lowest || !std::isfinite(error))return;
    const float x=size*((a+.5f)*c+(b+.5f)*s);
    const float y=size*sign*((a+.5f)*s-(b+.5f)*c);
    lowest=error;
    best={cx*x-cy*y,cy*x+cx*y,center+turn,size,sqrtf(error/used),x*scan.increment,used};
  };
  constexpr float step=pi/90.f;
  for(int i=-22;i<=22;++i)candidate(i*step);
  const float angle=best.yaw-center;
  for(int i=-3;i<=3;++i)candidate(std::clamp(angle+i*step*.25f,-pi/4,pi/4));
  if(!(best.size>0 && std::isfinite(best.size) && best.rms<.04f+best.pitch && std::isfinite(best.x) && std::isfinite(best.y)))return {};
  return best;
}

// A wall edge can have two depth discontinuities as well. Reject fits
// which cross a static wall, even if their center falls on drivable space.
// Sample the interior and all four edges, in the fitted object's frame.
// fits_free_space 함수는 KN_Yeon 담당 (Git 이력 기준)
template<class Map>
inline bool fits_free_space(const Map& map,const BoxFit& box){
  if(!box || !std::isfinite(box.size) || !map.base_free_disc(box.x,box.y,.095f))return false;
  const float c=cosf(box.yaw),s=sinf(box.yaw);
  const int steps=std::max(2,int(ceilf(box.size/.08f)));
  for(int i=0;i<=steps;++i){
    const float u=(float(i)/steps-.5f)*box.size;
    for(int j=0;j<=steps;++j){
      const float v=(float(j)/steps-.5f)*box.size;
      if(map.static_blocked(box.x+c*u-s*v,box.y+s*u+c*v))return false;
    }
  }
  return true;
}

// Expand an occupied low-resolution beam back to the original noisy scan.
// An occluder, missing edge or field-of-view cut gives only a lower bound:
// retain the previous track and the raw occupied cells, never invent a side.
// measure_box 함수는 KN_Yeon 담당 (Git 이력 기준)
inline BoxFit measure_box(const BeamView& scan,int seed){
  if(!scan.ranges || !scan.valid(seed) || !(scan.increment>0))return {};
  auto edge=[&](int direction){
    int j=seed;
    for(;;){
      int next=j+direction;
      if(next<0 || next>=scan.count)return -1;
      if(!scan.valid(next)){
        if(scan.ranges[next]>=scan.maximum)return j;
        next+=direction;
        if(!scan.valid(next))return -1;
      }
      const float jump=scan.ranges[next]-scan.ranges[j];
      const float tolerance=.105f+2*scan.ranges[j]*scan.increment;
      if(jump>tolerance)return j;
      if(jump< -tolerance)return -1;
      j=next;
    }
  };
  const int first=edge(-1),last=edge(1);
  if(first<0 || last<0)return {};
  return fit_silhouette(scan,first,last);
}
}
