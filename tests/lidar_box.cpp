#include "el/lidar_box.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
using namespace el;
using namespace el::scenario;
// expect 함수는 KN_Yeon 담당 (Git 이력 기준)
static void expect(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(){
  std::mt19937 rng(2957);
  std::array<float,1080> ranges;
  BeamView scan{ranges.data(),int(ranges.size()),-2.35f,4.7f/(ranges.size()-1),.01f,18};
  auto render=[&](float distance,float bearing,float side,float yaw,bool noise){
    ranges.fill(10);
    const float c=cosf(yaw),s=sinf(yaw);
    std::normal_distribution<float> error(0,.015f+.001f*distance);
    for(int i=0;i<scan.count;++i){
      float t=scan.angle_min+i*scan.increment-bearing;
      float u=cosf(t-yaw),v=sinf(t-yaw),dx=distance*c,dy=-distance*s;
      auto near=[&](float d,float e){return (d-copysignf(.5f*side,e))/e;};
      auto far=[&](float d,float e){return (d+copysignf(.5f*side,e))/e;};
      float entry=fmaxf(near(dx,u),near(dy,v)),exit=fminf(far(dx,u),far(dy,v));
      if(entry>0 && entry<=exit)ranges[i]=entry+(noise?error(rng):0);
    }
    return int(std::lround((bearing-scan.angle_min)/scan.increment));
  };
  for(bool noise:{false,true})for(float side:{.14f,.22f,.36f,.49f,.63f}){
    int total=0,detected=0;float size_error=0,center_error=0;
    for(float d:{1.2f,2.6f,4.9f})for(int j=-22;j<=22;++j){
      const float bearing=.4f*sinf(j*.73f),yaw=j*.035f;
      auto fit=measure_box(scan,render(d,bearing,side,yaw,noise));
      ++total;if(!fit)continue;
      ++detected;
      size_error+=fabsf(fit.size-side);
      center_error+=hypotf(fit.x-d*cosf(bearing),fit.y-d*sinf(bearing));
    }
    std::cout<<noise<<" size "<<side<<" detections "<<detected<<"/"<<total
             <<" MAE "<<size_error/detected<<" center "<<center_error/detected<<std::endl;
    expect(detected>=total*.9f,"insufficient detections");
    expect(size_error/detected<(noise?.024f:.015f),"poor size estimate");
    expect(center_error/detected<(noise?.025f:.016f),"poor center estimate");
  }
  // Two independent sizes in the same frame. Neither track may borrow
  // the other's dimensions even when one beam is missing.
  const int left=render(2.1f,-.54f,.18f,.3f,true);
  const auto saved=ranges;
  const int right=render(3.4f,.51f,.53f,-.6f,true);
  for(int k=0;k<scan.count;++k)ranges[k]=fminf(saved[k],ranges[k]);
  ranges[right+1]=NAN;
  auto small=measure_box(scan,left),large=measure_box(scan,right);
  expect(small && large && fabsf(small.size-.18f)<.025f &&
         fabsf(large.size-.53f)<.025f,"simultaneous mixed sizes");
  struct Corner {
    // static_blocked 함수는 KN_Yeon 담당 (Git 이력 기준)
    bool static_blocked(float x,float y)const{return x>=1.5f && y>=.15f;}
    // base_free_disc 함수는 KN_Yeon 담당 (Git 이력 기준)
    bool base_free_disc(float x,float y,float r)const{return !static_blocked(x+r,y+r);}
  };
  expect(!fits_free_space(Corner{},{1,0,.2f,2.f}),"wall face cannot be a box");
  expect(fits_free_space(Corner{},{1,0,.2f,.64f}),"free large box");
  int i=render(2.f,.4f,.42f,.2f,false);
  ranges[i+2]=.55f;
  expect(!measure_box(scan,i),"partial silhouette cannot shrink a box");
  i=render(2.f,2.34f,.42f,.2f,false);
  expect(!measure_box(scan,i),"field of view clipping");
  ranges.fill(NAN);
  expect(!measure_box(scan,i) && !measure_box({},0),"empty scan");
}
