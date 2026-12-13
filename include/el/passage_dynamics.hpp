#pragma once
#include "el/dynamics.hpp"
namespace el::scenario {
// At fixed speed the single-track yaw/slip equations are linear in yaw rate,
// slip angle and wheel angle. Integrate their three unit responses once per
// planning request; each search expansion then needs only three dot products.
struct PassageDynamics {
  struct Change {float rate=0,slip=0,turn=0;};
  Change response[3];
  // PassageDynamics 함수는 KN_Yeon 담당 (Git 이력 기준)
  PassageDynamics(float speed,float ds){
    const int steps=std::max(1,int(ceilf(ds/(speed*.005f))));
    const float dt=ds/(speed*steps);
    for(int k=0;k<3;++k){
      DynamicState st{};st.z[3]=speed;st.z[5]=(k==0);st.z[6]=(k==1);st.z[2]=(k==2);
      for(int i=0;i<steps;++i){
        float first[7],middle[7];derivative(st,0,0,Vehicle{},first);
        auto half=st;half.z[5]+=.5f*dt*first[5];half.z[6]+=.5f*dt*first[6];
        derivative(half,0,0,Vehicle{},middle);
        st.z[4]+=dt*half.z[5];st.z[5]+=dt*middle[5];st.z[6]+=dt*middle[6];
      }
      response[k]={st.z[5],st.z[6],st.z[4]};
    }
  }
  // step 함수는 KN_Yeon 담당 (Git 이력 기준)
  Change step(float rate,float slip,float steer)const{
    const auto& r=response[0];const auto& b=response[1];const auto& u=response[2];
    return {rate*r.rate+slip*b.rate+steer*u.rate,rate*r.slip+slip*b.slip+steer*u.slip,
            rate*r.turn+slip*b.turn+steer*u.turn};
  }
};
}
