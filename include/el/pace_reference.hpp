#pragma once
#include "el/bend_reference.hpp"

namespace el::scenario {
// Fit a periodic racing line to the supplied map at startup. Each variable
// is a lateral displacement of one sample. Penalize squared second differences,
// path length and displacement. The projection limits come from static walls.
// pace_reference 함수는 KN_Yeon 담당
inline Track pace_reference(const Track& input,const Memory& map,float length_weight=.033f,
                            float anchor=.00014f,float clearance=.50f){
  Track result=input;
  auto& p=result.points;
  if(p.size()<12)return result;
  if(hypotf(p.front().x-p.back().x,p.front().y-p.back().y)<.01f)p.pop_back();
  const int n=int(p.size());
  const float length=p.back().s+hypotf(p.back().x-p.front().x,p.back().y-p.front().y);
  if(!(length>0.f && anchor>0.f && length_weight>=0.f && clearance>0.f))return result;
  std::vector<float> nx(n),ny(n),x(n),y(n),prev(n),offset(n),lo(n),hi(n);
  const auto bounds=track_widths(result,map);
  for(int i=0;i<n;++i){
    nx[i]=-sinf(p[i].yaw);ny[i]=cosf(p[i].yaw);
    lo[i]=fmaxf(-.62f,bounds[i].lo+clearance);
    hi[i]=fminf(.62f,bounds[i].hi-clearance);
    if(lo[i]>hi[i])lo[i]=hi[i]=0;
  }
  // For the periodic first and second differences the squared spectral
  // norms are bounded by 4 and 16. Use a projected accelerated gradient
  // step with these bounds. The iteration budget is paid once at startup.
  const float step=1.f/(16.f+4.f*length_weight+anchor);
  const float alpha=sqrtf(anchor*step),momentum=(1.f-alpha)/(1.f+alpha);
  for(int k=0;k<1200;++k){
    for(int i=0;i<n;++i){
      x[i]=p[i].x+nx[i]*offset[i];
      y[i]=p[i].y+ny[i]*offset[i];
    }
    for(int i=0;i<n;++i){
      const int l=(i+n-1)%n,r=(i+1)%n,ll=(l+n-1)%n,rr=(r+1)%n;
      auto gradient=[&](const std::vector<float>& z){
        const float bend=(z[i]-z[l])+(z[i]-z[r]);
        return (2.f+length_weight)*bend-(z[l]-z[ll])-(z[l]-z[i])-(z[r]-z[i])-(z[r]-z[rr]);
      };
      const float g=nx[i]*gradient(x)+ny[i]*gradient(y)+anchor*offset[i];
      const float next=clamp(offset[i]-step*g,lo[i],hi[i]);
      offset[i]=next+momentum*(next-prev[i]);
      prev[i]=next;
    }
  }
  // Preserve the approach to a blind bend. Fade toward the original
  // steering setup where the local radius approaches full lock.
  const Track setup=bend_reference(result,map);
  std::vector<float> weights(n);
  for(int j=0;j<n;++j){
    const auto& a=p[(j+n-2)%n];const auto& b=p[(j+2)%n];
    const float turn=fabsf(wrap(b.yaw-a.yaw))/fmaxf(.01f,hypotf(b.x-a.x,b.y-a.y));
    const float tight=clamp((turn-.58f)/.28f,0.f,1.f);
    if(tight==0.f)continue;
    for(int i=0;i<n;++i){
      const float ahead=std::remainder(p[j].s-p[i].s,length);
      const float t=clamp((fabsf(ahead-.55f)-.55f)/2.15f,0.f,1.f);
      weights[i]=fmaxf(weights[i],tight*(1.f-t*t*(3.f-2.f*t)));
    }
  }
  for(int i=0;i<n;++i){
    const float weight=weights[i];
    x[i]=(p[i].x+nx[i]*prev[i])*(1.f-weight)+setup.points[i].x*weight;
    y[i]=(p[i].y+ny[i]*prev[i])*(1.f-weight)+setup.points[i].y*weight;
  }
  for(int i=0;i<n;++i){p[i].x=x[i];p[i].y=y[i];}
  float station=0.f;
  for(int i=0;i<n;++i){
    const auto& a=p[(i+n-1)%n];const auto& b=p[(i+1)%n];
    if(i)station+=hypotf(p[i].x-a.x,p[i].y-a.y);
    p[i].s=station;p[i].yaw=atan2f(b.y-a.y,b.x-a.x);
  }
  return result;
}
}
