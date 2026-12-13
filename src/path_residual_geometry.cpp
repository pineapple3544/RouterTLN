#include "el/path_residual.hpp"
#include <algorithm>
namespace el::scenario {
namespace {
// station 함수는 KN_Yeon 담당 (Git 이력 기준)
int station(const Frame& f,float x,float y){
  int nearest=0;float best=INFINITY;
  for(int i=0;i<points;++i){
    float d=hypotf(x-f.ref[i].x,y-f.ref[i].y);
    if(d<best){best=d;nearest=i;}
  }
  return nearest;
}
// lateral 함수는 KN_Yeon 담당 (Git 이력 기준)
float lateral(const Row& r,float x,float y){
  return -(x-r.x)*sinf(r.yaw)+(y-r.y)*cosf(r.yaw);
}
}
// associate_path 함수는 KN_Yeon 담당 (Git 이력 기준)
bool associate_path(const Frame& f,const Request& req,const Path& prior,PathFeatures& x,
                 Hypothesis& obs,std::array<int,2>& sides){
  const auto& h=prior.hypothesis;const auto& car=req.frame.car;
  if(!h.count||prior.candidate<0||prior.candidate>=lattice_candidates||prior.short_horizon||
     prior.recovery_sweep||prior.refined_lattice)return false;
  x.fill(0);obs=h;
  for(int j=0;j<h.count;++j){
    const auto b=h.boxes[j];const int n=station(f,b.x,b.y);const auto r=f.ref[n];
    if(n==0||n>34||(b.x-car.x)*cosf(car.yaw)+(b.y-car.y)*sinf(car.yaw)<=0)return false;
    float sx=0,sy=0;int hits=0;
    for(const auto& xy:req.returns){
      float d=hypotf(xy[0]-b.x,xy[1]-b.y);
      if(d>.36f)continue;
      if(h.count==2&&hypotf(xy[0]-h.boxes[1-j].x,xy[1]-h.boxes[1-j].y)<d)continue;
      sx+=xy[0];sy+=xy[1];++hits;
    }
    if(hits<2)return false;
    sx/=hits;sy/=hits;
    float a=atan2f(sy-car.y-.27f*sinf(car.yaw),sx-car.x-.27f*cosf(car.yaw));
    obs.boxes[j]={sx+.5f*b.size*cosf(a),sy+.5f*b.size*sinf(a),b.size};
    float dx=obs.boxes[j].x-b.x,dy=obs.boxes[j].y-b.y;
    float side=lateral(r,prior.p[n].x,prior.p[n].y)-lateral(r,b.x,b.y);
    sides[j]=side>0?1:-1;
    int k=j*7;
    x[k++]=n/48.f;x[k++]=lateral(r,b.x,b.y);x[k++]=b.size;
    x[k++]=cosf(r.yaw)*dx+sinf(r.yaw)*dy;x[k++]=-sinf(r.yaw)*dx+cosf(r.yaw)*dy;
    x[k++]=sides[j];x[k]=std::min(hits,12)/12.f;
  }
  return true;
}
// finish_path_features 함수는 KN_Yeon 담당 (Git 이력 기준)
void finish_path_features(const Frame& f,const Request& req,const Path& prior,
                          const Hypothesis& obs,PathFeatures& x){
  int k=14;
  for(int i=0;i<points;i+=3){
    const auto r=f.ref[i];
    x[k++]=lateral(r,prior.p[i].x,prior.p[i].y);x[k++]=r.lo;x[k++]=r.hi;x[k++]=wrap(r.yaw-f.ref[0].yaw);
  }
  for(auto& p:prior.p){x[k++]=collision(req.view(),obs,p,.085f);x[k++]=collision(req.view(),obs,p,.14f);}
}
// path_inputs 함수는 KN_Yeon 담당 (Git 이력 기준)
bool path_inputs(const Frame& f,const Request& req,const Path& prior,PathFeatures& x,
                 Hypothesis& obs,std::array<int,2>& sides){
  if(!associate_path(f,req,prior,x,obs,sides))return false;
  finish_path_features(f,req,prior,obs,x);
  return true;
}
// validate_correction 함수는 KN_Yeon 담당 (Git 이력 기준)
bool validate_correction(const Frame& f,const Request& req,const Path& prior,
                         const Hypothesis& obs,const std::array<int,2>& sides,
                         const std::array<float,4>& knots,Path& out){
  // Same Hermite basis and zero endpoint slopes as training. Changing four
  // knots before interpolation adds the predicted offsets at all 49 stations.
  if(evaluate(f,req.view(),obs,prior.candidate,out,nullptr,knots.data())>=invalid_cost)return false;
  for(int j=0;j<obs.count;++j){
    auto b=obs.boxes[j];int n=station(f,b.x,b.y);
    if(sides[j]*(lateral(f.ref[n],out.p[n].x,out.p[n].y)-lateral(f.ref[n],b.x,b.y))<=0)return false;
  }
  const auto car=req.frame.car;
  int near=0;float best=INFINITY;
  for(int i=0;i<points;++i){
    float d=hypotf(car.x-out.p[i].x,car.y-out.p[i].y);
    if(d<best){best=d;near=i;}
  }
  const auto& join=out.p[near];
  if(best>.13f||fabsf(wrap(join.yaw-car.yaw))>.20f||
     out.p[points-1].s-join.s<.30f+.15f*car.v+car.v*car.v/(2*f.brake))return false;
  PathPoint prev{};prev.x=car.x;prev.y=car.y;prev.yaw=car.yaw;
  for(int i=near;i<points;++i){
    const auto& next=out.p[i];const float dyaw=wrap(next.yaw-prev.yaw);
    const float pad=(hypotf(next.x-prev.x,next.y-prev.y)+.40f*fabsf(dyaw))*.25f;
    for(float u:{0.f,.5f,1.f}){
      PathPoint q{};q.x=prev.x+u*(next.x-prev.x);q.y=prev.y+u*(next.y-prev.y);q.yaw=prev.yaw+u*dyaw;
      if(collision(req.view(),obs,q,.085f+pad))return false;
    }
    prev=next;
  }
  out.path_corrected=true;
  return std::isfinite(out.cost);
}
}
