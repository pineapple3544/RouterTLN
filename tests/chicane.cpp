#include "el/chicane.hpp"
#include <iostream>
#include <stdexcept>

using namespace el;
using namespace el::scenario;
// check 함수는 KN_Yeon 담당 (Git 이력 기준)
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// A synthetic observed patch with a pair of square returns. Keep the full
// grid, clearance queries and vehicle model used by the production tracker.
namespace el {
struct OfflineSnapshot {
  // patch 함수는 KN_Yeon 담당 (Git 이력 기준)
  static void patch(Memory& map,const std::vector<MeasuredBlock>& pair,bool keep_walls=false){
    for(int j=0;j<map.height_;++j)for(int i=0;i<map.width_;++i){
      const int k=j*map.width_+i;
      const float x=map.x0_+(i+.5f)*map.resolution_;
      const float y=map.y0_+(j+.5f)*map.resolution_;
      if(!keep_walls)map.base_[k]=0;
      map.seen_[k]=2.;
      map.odds_[k]=-1.f;
      for(const auto& m:pair)
        if(fabsf(m.box.x-x)<.5f*m.box.size && fabsf(m.box.y-y)<.5f*m.box.size)map.odds_[k]=1.f;
    }
  }
};
}

// rejoin 함수는 KN_Yeon 담당 (Git 이력 기준)
static void rejoin(const char* yaml,float side){
  Frame f;
  f.car={-.10f,-4.f+side*.55f,-side*.41f,.14f,side*.35f};
  f.offset=side*.55f;
  f.brake=7.8f;
  for(int i=0;i<points;++i){
    f.ref[i]={i*f.spacing-.10f,-4.f,0,-.8f,.8f,-1.f,1.f};
  }
  Memory map(yaml);
  Control held{f.car.steer,0.f};
  OfflineSnapshot::patch(map,{});
  auto correction=rejoin_bend(f,map,2.,held);
  check(correction.speed>0 && correction.speed<=.75f,"recover a clear, slow forward arc after a lost handoff");
  check(!rejoin_bend(f,map,6.,held).speed,"a stale map cannot validate a new forward arc");
  auto fast=f;fast.car.v=2.f;
  check(!rejoin_bend(fast,map,2.,held).speed,"the short recovery is for a stopped or creeping car");
  std::vector<MeasuredBlock> wall;
  for(int i=-4;i<=4;++i)wall.push_back({{.64f,-4.f+i*.28f,.3f},.74f,0,0,0,true});
  OfflineSnapshot::patch(map,wall);
  check(!rejoin_bend(f,map,2.,held).speed,"brake when the full forward arc cannot be observed clear");
}

// exercise 함수는 KN_Yeon 담당 (Git 이력 기준)
static void exercise(const char* yaml,float mirror){
  // Rounded inputs from a noisy detection preceding a blocked S-bend.
  // A side choice made at the first partial view points into a wall at
  // the second obstacle. Both turns must work with that hint present.
  const auto y=[&](float v){return -4.f+mirror*(v+4.f);};
  Frame f;f.car={-.455f,y(-4.965f),mirror*1.636f,2.983f,mirror*.219f,mirror*3.f};
  f.slip=-mirror*.052f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=mirror*(1.73f+std::min(1.38f,i*.087f));
    r.wall_hi=mirror>0?1.5f:.55f;
    r.wall_lo=mirror>0?-.55f:-1.5f;
    if(i>=5 && i<=11){
      if(mirror>0)r.wall_hi=.51f;
      else r.wall_lo=-.51f;
    }
  }
  std::vector<MeasuredBlock> pair={
    {{-1.965f,y(-4.031f),.3f},1.942f,mirror*.102f,mirror*3.115f,int(mirror),true},
    {{-2.974f,y(-3.900f),.3f},2.953f,mirror*.007f,mirror*2.998f,0,true}};
  Chicane maneuver;
  auto stale=pair;stale.back().fresh=false;
  check(!maneuver.observe(f,stale,2.),"stale exit cannot start a crossing");
  auto divided=pair;divided.push_back(pair.front());divided.back().ahead=2.15f;
  check(!maneuver.observe(f,divided,2.),"do not skip intervening obstacles");
  Frame open=f;
  for(auto& r:open.ref){r.wall_hi=1.6f;r.wall_lo=-1.6f;}
  check(!maneuver.observe(open,pair,2.),"same-side route has room");
  std::reverse(pair.begin(),pair.end());
  check(maneuver.observe(f,pair,2.),"both exits must be considered before committing to the first side");
  Memory map(yaml);
  OfflineSnapshot::patch(map,pair);
  Control prev={-.018f*mirror,2.f};
  Chicane high;
  Frame early=f;
  early.car={-.4486f,y(-5.059f),mirror*1.5207f,3.3877f,mirror*.3009f,mirror*3.9097f};
  std::vector<MeasuredBlock> entry={
    {{-2.019f,y(-4.028f),.3f},2.083f,mirror*.101f,mirror*3.115f,-int(mirror),true},
    {{-3.116f,y(-3.934f),.3f},3.174f,mirror*.064f,mirror*2.953f,0,true}};
  check(high.observe(early,entry,2.),"detect a longer chicane at speed");
  Control entering=high.follow(early.car,map,2.,-mirror*.0485f,{mirror*.314f,2.11f},3.25f);
  check(entering.speed>2.15f && entering.speed<3.f && mirror*entering.steer<.25f,
        "unwind the rack and retain pace when a faster crossing fits");
  Chicane old=maneuver;
  check(!old.follow(f.car,map,6.,f.slip,prev,3.f).speed,"expire a maneuver without live evidence");
  Chicane blind=maneuver;
  Memory unseen(yaml);
  check(!blind.follow(f.car,unseen,2.,f.slip,prev,3.f).speed,"unobserved stopping distance");
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  float exit_speed=0;
  for(int tick=0;tick<300;++tick){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"crossing swept clearance");
    if(fabsf(car.x+1.965f)<.03f && mirror*(car.y-y(-4.031f))>.36f)first=true;
    if(fabsf(car.x+2.974f)<.03f && mirror*(car.y-y(-3.900f))<-.36f)second=true;
    if(first && second)break;
    auto u=maneuver.follow(car,map,2.+.01*tick,dyn.z[6],prev,3.25f);
    if(!(u.speed>0)){
      std::cerr<<"No path at tick "<<tick<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    check(u.speed<=3.25f && fabsf(u.steer)<=.4f,"actuator bounds");
    if(car.x< -2.71f)exit_speed=fmaxf(exit_speed,u.speed);
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"cross between the two obstacles and clear the exit");
  check(exit_speed>2.3f,"recover speed after clearing the first obstacle");
}

// The partial face of a receding second box can be displaced by about
// 10 cm. A coarse set of turn-in times misses this narrow entry completely.
// off_center 함수는 KN_Yeon 담당 (Git 이력 기준)
static void off_center(const char* yaml,int irregular){
  Frame f;
  f.car={-.38434f,-4.99703f,1.2925f,3.679f,.04566f,1.36122f};
  f.slip=-.0001f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.706f+std::min(1.4f,.09f*i);
    r.wall_hi=i>=5 && i<=11?.51f:1.5f;r.wall_lo=-.65f;
  }
  std::vector<MeasuredBlock> pair={
    {{-1.480f,-3.981f,.3f},1.496f,.001f,2.932f,-1,true},
    {{-2.533f,-3.839f,.3f},2.556f,-.086f,3.117f,0,true}};
  Memory map(yaml);
  auto placed=pair;
  placed[1].box={-2.48f,-3.93f,.3f};
  OfflineSnapshot::patch(map,placed,true);
  Chicane maneuver;
  check(maneuver.observe(f,pair,2.),"observe a shorter staggered pair");
  Control prev={-.036f,1.55f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int tick=0;tick<330;++tick){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"do not clip the outside wall");
    if(fabsf(car.x+1.48f)<.03f && car.y>-3.62f)first=true;
    if(fabsf(car.x+2.48f)<.03f && car.y<-4.29f)second=true;
    if(first && second)break;
    // Vary the sensor interval and the measured pose. The physical model
    // is advanced from its own state and never receives the perturbation.
    if(irregular && tick%(5+irregular)==3){
      dyn=physics_step(dyn,prev,Vehicle{});
      continue;
    }
    State measured=car;
    if(irregular && tick){
      measured.x+=.014f*sinf(.12f*tick+irregular);
      measured.y+=.018f*sinf(.09f*tick+irregular);
      measured.yaw+=.02f*sinf(.20f*tick+irregular);
    }
    const auto u=maneuver.follow(measured,map,2.+.01*tick,dyn.z[6],prev,3.25f);
    if(!(u.speed>0)){
      std::cerr<<"Short entry failed at "<<tick<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"exit the short staggered pair even with a partial detection");
}

// Measured lateral velocity and steering on approach. The second box is
// initially hidden by the near face, but the outer wall narrows ahead.
// blind_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
static void blind_entry(const char* yaml){
  Frame f;f.car={-.4315f,-5.0393f,1.3855f,3.3489f,.3112f,3.758f};
  f.slip=.0025f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.692f+std::min(1.43f,.089f*i);
    r.wall_hi=i>=7 && i<=11?.44f:1.45f;
    r.wall_lo=i>=23?-.50f:-1.35f;
    r.x=-2.f-(i-16)*f.spacing;
    r.y=-3.93f+.04f*(i-16)/8;
  }
  std::vector<MeasuredBlock> first={{{-1.9984f,-4.0219f,.3f},2.045f,.0943f,3.115f,-1,true}};
  Memory map(yaml);
  OfflineSnapshot::patch(map,first,true);
  Chicane bend;
  Frame straight=f;
  for(auto& r:straight.ref)r.wall_lo=-1.35f;
  check(!bend.observe(straight,first,2.),"do not plan a return when the outer wall stays open");
  check(bend.observe(f,first,2.),"set up a return before the second face is visible");
  Control prev={.395f,2.106f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool entered=false,exited=false;
  for(int tick=0;tick<300;++tick){
    const auto car=basic(dyn);
    if(tick==42){
      first.push_back({{-2.96f,-3.79f,.3f},3.045f,-.10f,3.01f,1,true});
      OfflineSnapshot::patch(map,first,true);
      f.car=car;
      check(bend.observe(f,first,2.42),"incorporate the newly visible box");
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"safe even on reveal");
    if(fabsf(car.x+2.f)<.035f && car.y>-3.65f)entered=true;
    if(fabsf(car.x+2.96f)<.035f && car.y<-4.2f)exited=true;
    if(entered && exited)break;
    const auto u=bend.follow(car,map,2.+.01*tick,dyn.z[6],prev,3.25f);
    if(!(u.speed>0)){
      std::cerr<<"Occluded turn failed at "<<tick<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(entered && exited,"keep steering room through a late reveal");
}

// The narrow side of a turn can open before a late apex. Recheck the
// full inside arc, including the nose and the braking arc past the box.
// inside_turn 함수는 KN_Yeon 담당 (Git 이력 기준)
static void inside_turn(const char* yaml){
  Frame f;
  f.car={-.49136f,-5.22551f,1.32646f,3.64756f,.29484f,3.14217f};
  f.slip=.0094f;
  f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.612f+std::min(1.52f,.09f*i);
    r.wall_hi=.55f;r.wall_lo=-1.25f;
  }
  const std::vector<MeasuredBlock> gate={
    {{-1.956f,-3.824f,.3f},2.182f,-.104f,3.115f,-1,true}};
  Memory map(yaml);
  OfflineSnapshot::patch(map,gate,true);
  Control prev={.0484f,1.55f};
  Chicane bend;
  check(bend.observe(f,gate,2.),"consider the inside of a late apex");
  Chicane blind=bend;
  Memory unseen(yaml);
  check(!blind.follow(f.car,unseen,2.,f.slip,prev,3.25f).speed,"unseen inside braking path");
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool inside=false;
  for(int i=0;i<150;++i){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"inside swept clearance");
    if(car.x<=-2.15f && car.y<-4.22f){inside=true;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Inside turn failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    check(u.speed<=3.25f && fabsf(u.steer)<=.4f,"inside actuator bounds");
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(inside,"clear the inside without swinging into the outside wall");
}

// A pair beyond the apex leaves ample room inside the corner even
// though the wall was close a metre earlier. Commit to the same side
// whether or not the farther box has already come into view.
// exit_pair 함수는 KN_Yeon 담당 (Git 이력 기준)
static void exit_pair(const char* yaml,bool hidden){
  Frame f;f.car={-.49136f,-5.22551f,1.32646f,3.64756f,.29484f,3.14217f};
  f.slip=.0094f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.61f+std::min(1.52f,.089f*i);
    r.x=-2.48f-(i-22)*f.spacing;
    r.y=-3.93f+.07f*(i-22)/8;
    r.wall_hi=std::max(.44f,.44f+.065f*(i-9));
    r.wall_lo=i>=21?-.52f:-1.35f;
  }
  std::vector<MeasuredBlock> pair={
    {{-2.48f,-4.03f,.3f},2.70f,.10f,3.13f,-1,true},
    {{-3.50f,-3.85f,.3f},3.70f,.10f,2.70f,1,true}};
  Memory map(yaml);
  OfflineSnapshot::patch(map,pair,true);
  if(hidden)pair.pop_back();
  Chicane bend;
  check(bend.observe(f,pair,2.),"observe a tight exit after the corner opens");
  Control prev={.0484f,1.55f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool passed=false;
  for(int i=0;i<170;++i){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"exit swept clearance");
    if(car.x<=-2.64f){passed=car.y<-4.42f;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed)break;
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(passed,"stay inside both obstacles on an opening exit");
}

// The far face is partially occluded. Once its closer edge is visible,
// a shallow entry no longer has the distance needed for the reversal.
// delayed_edge 함수는 KN_Yeon 담당 (Git 이력 기준)
static void delayed_edge(const char* yaml,bool early,int phase,bool visible=false){
  Frame f;
  f.car=early?State{-.3502f,-5.0659f,1.1588f,3.5783f,.2663f,1.8985f}:
              State{-.4206f,-4.9984f,1.4421f,3.1232f,.1911f,2.6024f};
  f.slip=early?.01869f:-.00636f;f.brake=7.8f;
  Control prev=early?Control{-.0843f,2.54f}:Control{.16f,2.15f};
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.69f+std::min(1.44f,.09f*i);
    r.wall_hi=.44f+.065f*std::max(0,i-8);
    r.wall_lo=i>=19?-.51f:-1.15f;
  }
  std::vector<MeasuredBlock> gates=early?std::vector<MeasuredBlock>{
    {{-1.602f,-4.029f,.3f},1.673f,.071f,2.982f,-1,true},
    {{-2.489f,-3.882f,.3f},2.574f,-.043f,3.131f,0,true}}:
    std::vector<MeasuredBlock>{
    {{-2.049f,-3.975f,.3f},2.065f,.049f,3.131f,0,true},
    {{-3.135f,-3.916f,.3f},3.146f,.05f,2.953f,0,true}};
  if(phase){
    f.car.x+=.035f*sinf(1.35f*phase);
    f.car.y+=.05f*sinf(.925f*phase);
    f.car.yaw+=.109f*sinf(.651f*phase);
    f.car.steer+=.055f*sinf(.724f*phase);
    f.car.yaw_rate+=.6f*cosf(.53f*phase);
    f.car.v+=.185f*sinf(.56f*phase);
    f.slip+=.027f*sinf(1.87f*phase);
    prev.steer+=.042f*sinf(.88f*phase);
  }
  if(visible){
    // A slight difference in the yaw rate moves the turn-in point
    // between two coarse samples. The braking arc must still clear.
    f.car={-.405299f,-5.039244f,1.432481f,3.175123f,.171765f,2.791212f};
    f.slip=-.0047164f;
    prev.steer=.120033f;
  }
  auto measured=gates;
  gates[0].box={early?-1.50f:-1.98f,early?-4.08f:-4.03f,.3f};
  gates[1].box={early?-2.48f:-2.96f,early?-3.93f:-3.79f,.3f};
  Memory map(yaml);
  if(visible)OfflineSnapshot::patch(map,gates,true);
  else OfflineSnapshot::patch(map,{gates[0]},true);
  Chicane bend;
  check(bend.observe(f,measured,2.),"partially occluded crossing");
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    if(i==40+phase){
      OfflineSnapshot::patch(map,gates,true);
      f.car=car;
      for(auto& gate:gates)gate.ahead-=.93f;
      bend.observe(f,gates,2.+.01*i);
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"partial face clearance");
    if(fabsf(car.x-gates[0].box.x)<.04f && car.y-gates[0].box.y>.38f)first=true;
    if(car.x<=gates[1].box.x && car.y<gates[1].box.y-.38f){second=true;break;}
    State pose=car;
    if(phase && i){
      pose.x+=.012f*sinf(.13f*i+phase);
      pose.y+=.012f*sinf(.09f*i+phase);
      pose.yaw+=.014f*sinf(.18f*i+phase);
    }
    const auto u=bend.follow(pose,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Phase "<<phase<<" late edge "<<early<<" failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"preserve the crossing with a late edge");
}

// The first return is offset to the outside but the inside wall still
// covers the approach. The distant gate is hidden for the first 18 ticks.
// narrow_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
static void narrow_entry(const char* yaml){
  Frame f;
  f.car={-.42192f,-5.27445f,1.03648f,4.06757f,.01124f,-.35272f};
  f.slip=.06264f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.59f+std::min(1.54f,.095f*i);
    r.x=-1.48f-(i-14)*f.spacing;
    r.y=-3.98f+.05f*(i-14)/8;
    r.wall_hi=i<8?1.5f:.44f+.07f*std::max(0,i-10);
    r.wall_lo=-std::max(.50f,1.47f-.11f*(i-14));
  }
  std::vector<MeasuredBlock> boxes={{{-1.4573f,-3.9026f,.3f},1.7438f,-.0805f,2.932f,0,true}};
  Chicane bend;
  Frame far=f;
  far.car={-.69872f,-5.95828f,1.22482f,3.84f,.01779f,-1.147f};
  for(int i=0;i<points;++i){
    auto& r=far.ref[i];
    r.x=-1.48f-(i-19)*far.spacing;
    r.y=-3.98f+.05f*(i-19)/8;
    r.wall_hi=i<13?1.5f:.44f+.07f*std::max(0,i-15);
    r.wall_lo=-std::max(.5f,1.47f-.11f*(i-19));
  }
  auto distant=boxes;
  distant[0]={{-1.471f,-3.989f,.3f},2.436f,.007f,2.932f,0,true};
  check(!bend.observe(far,distant,2.),"avoid a premature approach to an occluded bend");
  check(bend.observe(f,boxes,2.),"project a return through a narrow opening");
  Memory map(yaml);
  OfflineSnapshot::patch(map,boxes,true);
  Control prev={.22936f,2.106f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    if(i==18){
      boxes[0].ahead=1.15f;
      boxes.push_back({{-2.48f,-3.93f,.3f},2.15f,0.f,3.13f,0,true});
      OfflineSnapshot::patch(map,boxes,true);
      f.car=car;
      check(bend.observe(f,boxes,2.18),"use the now-visible face");
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"wide entry swept clearance");
    if(fabsf(car.x+1.46f)<.04f && car.y>-3.47f)first=true;
    if(car.x<=-2.48f && car.y<-4.32f){second=true;break;}
    auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!(u.speed>0)){
      std::cerr<<"Narrow entry failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    if(i==0)check(u.speed<=2.15f,"allow room to brake for the hidden return");
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"reserve room while approaching from high speed");
}

// The first sliver of the farther obstacle overestimates its distance.
// Preserve a safe approach until the full edge can be localized.
// retain_approach 함수는 KN_Yeon 담당 (Git 이력 기준)
static void retain_approach(const char* yaml){
  Frame f;
  f.car={-.45604f,-5.11259f,1.36692f,3.64691f,.35148f,3.43874f};
  f.slip=.01091f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.657f+std::min(1.47f,.089f*i);
    r.x=-2.99f-(i-25)*f.spacing;
    r.y=-3.89f+.04f*(i-25)/8;
    r.wall_hi=i<=11?.44f:.44f+.095f*(i-11);
    r.wall_lo=i>=24?-.54f:-1.15f;
  }
  std::vector<MeasuredBlock> gates={{{-2.053f,-3.960f,.3f},2.172f,.034f,3.131f,-1,true}};
  Chicane bend;
  check(bend.observe(f,gates,2.),"prepare for the hidden exit");
  Memory map(yaml);
  gates[0].box={-1.98f,-4.03f,.3f};
  OfflineSnapshot::patch(map,gates,true);
  Control prev={.1542f,2.35f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    if(i==6 || i==44){
      if(i==6){
        gates[0]={{-2.096f,-3.990f,.3f},2.018f,.064f,3.131f,-1,true};
        gates.push_back({{-3.181f,-4.056f,.3f},3.06f,.196f,2.901f,0,true});
        auto edges=gates;
        edges[0].box={-1.98f,-4.03f,.3f};
        edges[1].box={-2.98f,-3.89f,.3f};
        OfflineSnapshot::patch(map,edges,true);
      }else{
        gates[0]={{-1.98f,-4.03f,.3f},1.06f,.10f,3.115f,-1,true};
        gates[1]={{-2.98f,-3.89f,.3f},2.06f,0.f,3.f,1,true};
        OfflineSnapshot::patch(map,gates,true);
      }
      f.car=car;
      check(bend.observe(f,gates,2.+.01*i),"recognize the next measurement");
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"rechecked approach clearance");
    if(fabsf(car.x+1.98f)<.04f && car.y>-3.65f)first=true;
    if(car.x<=-2.98f && car.y<-4.27f){second=true;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Transient face failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"do not drop the safe turn on a transient face");
}

// A few centimetres of localization error on the first box must not
// change which direction we reserve before the second one is visible.
// shallow_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
static void shallow_entry(const char* yaml,float edge){
  Frame f;
  f.car={-.51934f,-5.35459f,1.20743f,4.24859f,.13654f,.74124f};
  f.slip=.0512f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.564f+std::min(1.56f,.083f*i);
    r.x=-3.02f-(i-27)*f.spacing;
    r.y=-3.89f+.04f*(i-27)/8;
    r.wall_hi=std::max(.44f,1.04f+.07f*(i-19));
    r.wall_lo=-std::max(.48f,.84f-.039f*(i-19));
  }
  std::vector<MeasuredBlock> gates={{{-1.989f,-3.928f-edge,.3f},2.34f,edge,3.115f,0,true}};
  Chicane bend;
  check(bend.observe(f,gates,2.),"reserve the return even with a small initial offset");
  Memory map(yaml);
  gates[0].box={-1.98f,-4.03f,.3f};
  OfflineSnapshot::patch(map,gates,true);
  Control prev={.33382f,2.107f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    if(i==12 || i==49){
      if(i==12){
        gates[0]={{-2.096f,-3.990f,.3f},2.018f,.064f,3.131f,-1,true};
        gates.push_back({{-3.181f,-4.056f,.3f},3.06f,.196f,2.901f,0,true});
      }else{
        gates[0]={{-1.98f,-4.03f,.3f},1.06f,.10f,3.115f,-1,true};
        gates[1]={{-2.98f,-3.89f,.3f},2.06f,0.f,3.f,1,true};
        OfflineSnapshot::patch(map,gates,true);
      }
      f.car=car;
      check(bend.observe(f,gates,2.+.01*i),"update partially visible chord");
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"shallow entry clearance");
    if(fabsf(car.x+1.98f)<.04f && car.y>-3.65f)first=true;
    if(car.x<=-2.98f && car.y<-4.27f){second=true;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Shallow entry failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"early geometry leaves the rack time to unwind");
}

// The opposing wall closes well after this second gate. With the wide
// radius, two gates still leave a same-side corridor.
// open_chord 함수는 KN_Yeon 담당 (Git 이력 기준)
static void open_chord(float mirror){
  Frame f;
  f.car.yaw=1.6f*mirror;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=(1.6f+std::min(1.2f,i*.065f))*mirror;
    const float outside=std::max(.49f,1.07f-.083f*(i-24));
    const float inside=.50f+.065f*std::max(0,i-6);
    r.wall_hi=mirror>0?inside:outside;
    r.wall_lo=mirror>0?-outside:-inside;
  }
  const std::vector<MeasuredBlock> gates={
    {{0.f,0.f,.3f},2.f,0,2.6f*mirror,0,true},
    {{-1.f,.34f*mirror,.3f},3.f,-.10f*mirror,2.8f*mirror,0,true}};
  Chicane bend;
  check(!bend.observe(f,gates,2.),"keep the same side with usable exit clearance");
}

// There is room for a shorter route around the inside of both boxes
// when the first bend starts far enough before the apex.
// direct_inside 함수는 KN_Yeon 담당 (Git 이력 기준)
static void direct_inside(const char* yaml){
  Frame f;
  f.car={-.51934f,-5.35459f,1.20743f,4.24859f,.13654f,.74124f};
  f.slip=.0512f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=1.564f+std::min(1.56f,.083f*i);
    r.wall_hi=std::max(.44f,1.04f+.07f*(i-19));
    r.wall_lo=-std::max(.48f,.84f-.039f*(i-19));
  }
  const std::vector<MeasuredBlock> pair={
    {{-1.98f,-4.03f,.3f},2.34f,.10f,3.115f,0,true},
    {{-2.98f,-3.89f,.3f},3.34f,0.f,2.98f,0,true}};
  Chicane bend;
  check(bend.observe(f,pair,2.),"observe the second obstacle at the apex");
  Memory map(yaml);
  OfflineSnapshot::patch(map,pair,true);
  Control prev={.33382f,2.107f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool passed=false;
  for(int i=0;i<140;++i){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"direct inside clearance");
    if(car.x<=-2.20f){passed=car.y< -4.40f;break;}
    auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(i==0)check(u.steer>=.32f,"turn onto a verified inside arc while it is reachable");
    if(!(u.speed>0))break;
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(passed,"take the verified shorter route");
}

// Passing both boxes on the same side leaves the axle pointing into
// the inner wall of the next bend. Use the free space between the boxes
// to reach the outside before the bend begins.
// before_bend 함수는 KN_Yeon 담당 (Git 이력 기준)
static void before_bend(const char* yaml){
  Frame f;
  f.car={-1.10352f,-8.00066f,2.10119f,3.05237f,-.13409f,-1.14572f};
  f.slip=-.01857f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    float d=i*f.spacing;
    auto& r=f.ref[i];
    r.yaw=1.812f-.34f*clamp(d/1.35f,0.f,1.f)+.23f*clamp((d-1.95f)/.92f,0.f,1.f)
        +1.28f*clamp((d-2.87f)/1.55f,0.f,1.f);
    r.wall_lo=-.5f-clamp(d-2.1f,0.f,1.8f);
    r.wall_hi=d>3.58f && d<4.32f?.49f:1.55f;
  }
  const std::vector<MeasuredBlock> pair={
    {{-.670f,-6.526f,.3f},1.354f,.005f,1.476f,1,true},
    {{-.581f,-5.026f,.3f},2.864f,.018f,1.706f,1,true}};
  Chicane bend;
  auto open=f;
  for(auto& r:open.ref)r.wall_hi=1.55f;
  check(!bend.observe(open,pair,2.),"avoid a forced switch before a wide bend");
  auto stale=pair;
  stale[1].fresh=false;
  check(!bend.observe(f,stale,2.),"late face confirmation before using a longer chord");
  check(bend.observe(f,pair,2.),"reserve entry space ahead of the closing wall");
  Memory map(yaml);
  OfflineSnapshot::patch(map,pair,true);
  Control prev={-.15141f,2.95f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int tick=0;tick<240;++tick){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"keep both boxes clear on the lead-in");
    if(fabsf(car.y+6.53f)<.04f && car.x< -1.08f)first=true;
    if(car.y> -5.01f && car.x>-.18f){second=true;break;}
    const auto u=bend.follow(car,map,2.+.01*tick,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Long chord failed at "<<tick<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"get outside the second box before turning back in");
}

// Each obstacle is near the inside. Once both faces are in view there
// is a continuous corridor on the outside of the second box.
// outer_lane 함수는 KN_Yeon 담당 (Git 이력 기준)
static void outer_lane(const char* yaml){
  Frame f;
  f.car={-1.28705f,-3.46225f,2.65114f,1.74137f,.4f,1.89209f};
  f.slip=.07772f;f.brake=7.8f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=2.89f+.24f*std::min(1.f,i*.18f)-.04f*std::max(i-9,0);
    r.wall_hi=.68f+.07f*i;
    r.wall_lo=-std::max(.48f,.55f-.036f*(i-13));
  }
  std::vector<MeasuredBlock> pair={
    {{-2.030f,-4.110f,.3f},.614f,.183f,3.115f,-1,true},
    {{-3.011f,-4.079f,.3f},1.574f,.189f,2.998f,0,true}};
  Chicane bend;
  Frame closing=f;
  for(auto& r:closing.ref)r.wall_lo=-.39f;
  check(!bend.observe(closing,pair,2.),"refuse an outside lane without clearance");
  auto stale=pair;
  stale[1].fresh=false;
  check(!bend.observe(f,stale,2.),"use fresh returns when staying outside");
  check(bend.observe(f,pair,2.),"use the measured outer corridor");
  Memory map(yaml),blind(yaml);
  pair[0].box={-1.98f,-4.03f,.3f};
  pair[1].box={-3.01f,-4.09f,.3f};
  OfflineSnapshot::patch(map,pair,true);
  Control prev={.39254f,1.70f};
  auto hidden=bend;
  check(!hidden.follow(f.car,blind,2.,f.slip,prev,3.25f).speed,"check visibility across the exit");
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<180;++i){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"stay clear on the outer approach");
    if(fabsf(car.x+1.98f)<.04f && car.y>-3.65f)first=true;
    if(car.x<=-3.02f && car.y>-3.71f){second=true;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Outer lane failed at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    if(i==0)check(u.speed>2.15f,"maintain speed on a verified same-side route");
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"use the outer corridor through both gates");
}

// A partly occluded second face can initially appear farther inside
// than the first. Reserve room at the apex until both centres settle.
// uncertain_apex 함수는 KN_Yeon 담당 (Git 이력 기준)
static void uncertain_apex(const char* yaml){
  Frame f;
  const int phase=4;
  f.car={-.2462f+.034f*sinf(1.35f*phase),-5.113f+.041f*sinf(.925f*phase),
         1.08f+.085f*sinf(.651f*phase),3.36f+.155f*sinf(.56f*phase),
         .248f+.042f*sinf(.724f*phase),1.45f+.4f*sinf(.53f*phase)};
  Control prev{.269f+.042f*sinf(.88f*phase),2.11f};
  f.slip=.03f+.022f*sinf(1.87f*phase);
  f.brake=7.8f;
  std::vector<MeasuredBlock> gates={
    {{-1.5f,-3.909f,.3f},1.64f,-.072f,2.9f,0,true},
    {{-2.56f,-3.983f,.3f},2.75f,.066f,3.13f,0,true}};
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    float offset=(i-int(lroundf(gates[0].ahead/f.spacing)))*f.spacing;
    r.yaw=1.62f+std::min(1.51f,.09f*i);
    r.x=-1.48f-offset;r.y=-3.98f+.045f*offset;
    r.wall_hi=std::max(.44f,.72f+.65f*offset);
    r.wall_lo=-std::max(.48f,1.47f-.85f*offset);
  }
  Chicane bend;
  check(bend.observe(f,gates,2.),"track measured pair before the turn");
  Memory map(yaml);
  gates[0].box={-1.46f,-3.88f,.3f};gates[1].box={-2.48f,-3.93f,.3f};
  OfflineSnapshot::patch(map,gates,true);
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool room=false,crossed=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"occluded apex clearance");
    if(fabsf(car.x+1.46f)<.04f && car.y>-3.36f)room=true;
    if(car.x<=-2.48f && car.y<-4.31f){crossed=true;break;}
    f.car=car;
    if(i){
      f.car.x+=.014f*sinf(i*.13f+phase);f.car.y+=.014f*sinf(i*.09f+phase);
      f.car.yaw+=.017f*sinf(i*.18f+phase);
    }
    if(i==40 || i==53){
      auto current=gates;
      for(auto& g:current)g.ahead-=i*.025f;
      bend.observe(f,current,2.+.01*i);
    }
    auto u=bend.follow(f.car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed)break;
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(room && crossed,"retain steering room at the outside apex");
}

// The measured pair is nearly transverse to the car. Its projection on
// the exit tangent is short while there is still room to prepare the turn.
// oblique_approach 함수는 KN_Yeon 담당 (Git 이력 기준)
static void oblique_approach(const char* yaml,bool blind){
  Frame f;
  f.car=blind?State{-1.027f,-5.652f,1.091f,2.40f,-.101f,-1.03f}:
              State{-.853f,-5.370f,.995f,2.555f,-.100f,-.684f};
  f.slip=blind?-.0253f:-.016f;f.brake=7.8f;
  const int apex=blind?14:11;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    const float d=(i-apex)*f.spacing;
    r.x=-1.06f-d;r.y=-3.93f-.2f*clamp(1.f-d*1.4f,0.f,1.f);
    r.yaw=clamp(2.60f+.80f*d,1.5f,3.12f);
    r.wall_hi=clamp(.44f+.60f*d,.44f,1.4f);
    r.wall_lo=-clamp(2.25f-1.4f*d,.65f,2.25f);
  }
  std::vector<MeasuredBlock> faces={
    {{-1.013f,-4.019f,.3f},1.415f,-.132f,2.627f,0,true},
    {{-1.911f,-3.632f,.3f},2.296f,-.297f,3.093f,0,true}};
  std::vector<MeasuredBlock> first={{{-.998f,-4.089f,.3f},1.697f,-.081f,2.527f,0,true}};
  auto pair=faces;
  pair[0].box={-.966f,-4.088f,.3f};
  pair[1].box={-1.973f,-3.728f,.3f};
  Memory map(yaml);
  OfflineSnapshot::patch(map,blind?std::vector<MeasuredBlock>{pair[0]}:pair,true);
  Chicane bend;
  check(bend.observe(f,blind?first:faces,2.),"identify a transverse approach");
  Control prev={blind?-.085f:.04f,2.8f};
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},
                    {prev.steer,prev.steer}};
  bool first_clear=false,exited=false;
  for(int i=0;i<320;++i){
    auto car=basic(dyn);
    if(blind && i==13){
      f.car=car;
      OfflineSnapshot::patch(map,pair,true);
      check(bend.observe(f,faces,2.13),"acquire the far edge at turn-in");
    }
    if(i==26 || i==39){
      f.car=car;
      auto seen=pair;
      for(auto& q:seen)q.ahead-=(i-(blind?13:0))*.023f;
      bend.observe(f,seen,2.+i*.01);
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"oblique turn clearance");
    if(fabsf(car.x-pair[0].box.x)<.035f && car.y>pair[0].box.y+.37f)first_clear=true;
    if(first_clear && car.x<=pair[1].box.x && car.y<pair[1].box.y-.37f){exited=true;break;}
    const auto u=bend.follow(car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(!u.speed){
      std::cerr<<"Oblique turn "<<blind<<" ended at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first_clear && exited,"cross the pair from a transverse approach");
}

// A partial return at the crest of the turn can make the projected
// exit look wider than the measured pair. Keep room to unwind the wheel
// while a second face resolves, including one skipped control tick.
// crest_pair 함수는 KN_Yeon 담당 (Git 이력 기준)
static void crest_pair(const char* yaml,int phase,bool blocked=true,bool brake_test=false,
                       bool opens=false){
  Frame f;
  f.car={-.4853f,-5.2199f,1.3172f,3.759f,.34185f,3.0203f};
  f.slip=.01763f;f.brake=7.8f;
  Control prev={.395f,2.11f};
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=clamp(1.613f+.087f*i,1.6f,3.12f);
    r.wall_hi=.44f+.067f*std::max(0,i-9);
    r.wall_lo=-clamp(.84f-.041f*(i-18),.50f,1.9f);
    r.x=-3.028f-(i-26)*f.spacing;r.y=-3.884f+.03f*(i-26)*f.spacing;
  }
  f.car.x+=.025f*sinf(1.35f*phase);
  f.car.y+=.039f*sinf(.925f*phase);
  f.car.yaw+=.073f*sinf(.651f*phase);
  f.car.steer+=.051f*sinf(.724f*phase);
  f.car.yaw_rate+=.41f*sinf(.53f*phase);
  f.car.v+=.17f*sinf(.56f*phase);
  f.slip+=.019f*sinf(1.87f*phase);
  prev.steer=clamp(prev.steer+.039f*sinf(.88f*phase),-.4f,.4f);
  std::vector<MeasuredBlock> near={{{-1.982f,-3.863f,.3f},2.204f,-.0646f,3.115f,0,true}};
  std::vector<MeasuredBlock> pair={
    {{-2.035f,-3.879f,.3f},2.032f,-.048f,3.131f,0,true},
    {{-2.991f,-3.821f,.3f},2.999f,-.070f,2.998f,0,true}};
  auto exact=pair;
  exact[0].box={-1.979f,-3.928f,.30f};
  exact[1].box={-2.977f,-3.893f,.30f};
  Memory map(yaml);
  const MeasuredBlock obstruction={{brake_test?-1.56f:-2.16f,brake_test?-4.45f:-4.57f,.3f},
                                     1.7f,.46f,3.12f,0,true};
  auto update=[&](std::vector<MeasuredBlock> measured){
    if(blocked)measured.push_back(obstruction);
    OfflineSnapshot::patch(map,measured,true);
  };
  update({exact.front()});
  Chicane bend;
  check(bend.observe(f,near,2.),"a narrow approach to the second bend");
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},
                    {prev.steer,prev.steer}};
  bool first=false,second=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    if(i==8 || i==22 || i==41 || i==61){
      if(i==8){
        if(opens)blocked=false;
        update(exact);
      }
      auto seen=i==8?pair:exact;
      if(i==22)seen[1].box.y-=.095f;
      for(auto& q:seen)q.ahead-=.022f*(i-8);
      f.car=car;
      bend.observe(f,seen,2.+i*.01);
    }
    check(!footprint(map,car,.04f) && !gym_front_blocked(map,car,.025f),"crest pair clearance");
    if(!blocked && car.x<=-2.20f){
      check(car.y<-4.36f,"reach the open inside lane");
      return;
    }
    if(fabsf(car.x+1.98f)<.035f && car.y>-3.53f)first=true;
    if(first && car.x<=-2.98f && car.y<-4.29f){second=true;break;}
    if(i==47){dyn=physics_step(dyn,prev,Vehicle{});continue;}
    auto pose=car;
    if(phase && i){
      pose.x+=.013f*sinf(i*.13f+phase);pose.y+=.013f*sinf(i*.09f+phase);
      pose.yaw+=.016f*sinf(i*.18f+phase);
    }
    const auto u=bend.follow(pose,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(i==0 && brake_test){
      check(!stopping_arc_clear(map,car) && u.speed==0,"reject a blocked held-wheel stopping arc");
      return;
    }
    if(i==0 && opens)check(u.steer<.30f,"wait until the inside braking arc is visible");
    if(i==8 && opens)check(u.steer>.30f,"revisit the inside line on first sight of the second face");
    if(i==0 && !blocked)check(u.steer>.30f,"use a verified inside lane before the far face appears");
    if(!u.speed){
      std::cerr<<"Crest pair "<<phase<<" ended at "<<i<<" ("<<car.x<<", "<<car.y<<")\n";
      break;
    }
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  check(first && second,"reach the far exit despite a shift in the visible edge");
}

// A second face can be offset by one incomplete scan. On a fast
// approach the steering rack starts near its limit. Retain room to
// turn across the chord even with delayed and quantized steering.
// braking_pair 함수는 KN_Yeon 담당 (Git 이력 기준)
static void braking_pair(const char* yaml,int phase){
  Frame f;
  f.car={-.478f,-5.218f,1.315f,3.807f,.354f,3.1f};
  f.slip=.017f;f.brake=7.8f;
  Control prev={.313f,2.11f};
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.yaw=clamp(1.613f+.087f*i,1.6f,3.13f);
    r.wall_hi=.44f+.067f*std::max(0,i-9);
    r.wall_lo=-clamp(.84f-.041f*(i-18),.50f,1.9f);
    r.x=-3.028f-(i-26)*f.spacing;r.y=-3.884f+.03f*(i-26)*f.spacing;
  }
  f.car.x+=.025f*sinf(1.35f*phase);
  f.car.y+=.039f*sinf(.925f*phase);
  f.car.yaw+=.073f*sinf(.651f*phase);
  f.car.steer+=.051f*sinf(.724f*phase);
  f.car.yaw_rate+=.41f*sinf(.53f*phase);
  f.car.v+=.17f*sinf(.56f*phase);
  f.slip+=.019f*sinf(1.87f*phase);
  prev.steer=clamp(prev.steer+.039f*sinf(.88f*phase),-.4f,.4f);
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},
                   {prev.steer,prev.steer}};
  float wheel=f.car.steer,queued=prev.steer,older=queued;
  dyn.z[2]=roundf(dyn.z[2]/.032f)*.032f;
  std::vector<MeasuredBlock> first={{{-1.926f,-3.980f,.30f},2.24f,.05f,3.093f,0,true}};
  std::vector<MeasuredBlock> pair={{{-2.f,-4.016f,.30f},2.05f,.088f,3.115f,0,true},
                                   {{-3.022f,-3.995f,.30f},3.06f,.107f,2.998f,0,true}};
  auto exact=pair;
  exact[0].box={-1.98f,-4.028f,.30f};
  exact[1].box={-2.977f,-3.893f,.30f};
  Memory visible(yaml),full(yaml);
  OfflineSnapshot::patch(visible,{exact[0]},true);
  OfflineSnapshot::patch(full,exact,true);
  Chicane bend;
  check(bend.observe(f,first,2.),"braking approach");
  bool clear=false;
  for(int i=0;i<300;++i){
    const auto car=basic(dyn);
    check(!footprint(full,car,.04f) && !gym_front_blocked(full,car,.025f),"braking pair clearance");
    if(car.x<=-2.98f){clear=car.y<-4.29f;break;}
    auto pose=car;
    pose.steer=wheel;
    wheel+=clamp(older-wheel,-.032f,.032f);older=queued;
    if(i){
      pose.x+=.013f*sinf(i*.13f+phase);pose.y+=.013f*sinf(i*.09f+phase);
      pose.yaw+=.016f*sinf(i*.18f+phase);
    }
    if(i==7 || i==22 || i==52 || i==68){
      f.car=pose;
      auto seen=i>30?exact:pair;
      if(i==22){seen[0].box.x-=.06f;seen[0].box.y-=.013f;}
      for(auto& q:seen)q.ahead-=.022f*(i-7);
      bend.observe(f,seen,2.+.01*i);
    }
    if(i%8!=3){
      const auto u=bend.follow(pose,i>=7?full:visible,2.+.01*i,dyn.z[6],prev,3.25f);
      if(!u.speed)break;
      prev=u;
    }
    queued=prev.steer;
    dyn=physics_step(dyn,prev,Vehicle{});
  }
  check(clear,"leave room for a crossing with the steering rack still turning");
}

// Regression for two measured silhouettes around a blind corner. The
// second fitting occurs after most of the turn, when re-applying the
// original entry angle test would discard the new gate. No layout files
// are passed to the tracker. Vary the reveal time and initial steering.
// occluded_gap 함수는 KN_Yeon 담당 (Git 이력 기준)
static bool occluded_gap(const char* yaml,int reveal,bool prompt,int shift){
  Memory map(yaml);
  Frame f; f.brake=7.8f;f.slip=.008f;
  f.car=prompt?State{-.451f,-5.115f,1.335f,3.957f,.210f,2.3f}
              :State{-.428f,-5.009f,1.397f,3.707f,.241f,2.75f};
  Control prev=prompt?Control{.207f,4.136f}:Control{.339f,2.106f};
  f.car.yaw+=shift*.012f;f.car.steer+=shift*.008f;
  const std::vector<MeasuredBlock> pair={
      {{-1.985f,-4.041f,.304f},2.099f,.113f,3.115f,-1,true},
      {{-2.998f,-3.993f,.301f},3.112f,.102f,2.998f,1,true}};
  std::vector<MeasuredBlock> first={pair.front()};
  OfflineSnapshot::patch(map,first,true);
  Chicane bend;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];r.yaw=1.66f+std::min(1.45f,.092f*i);
    r.x=-1.98f-(i-17)*f.spacing;
    r.y=-3.93f+.04f*(i-17)/8;
    r.wall_hi=.45f+.05f*fabsf(i-9.f);
    r.wall_lo=i>=23?-.50f:-1.25f;
  }
  if(!bend.observe(f,first,2.))return false;
  DynamicState dyn{{f.car.x,f.car.y,f.car.steer,f.car.v,f.car.yaw,f.car.yaw_rate,f.slip},{prev.steer,prev.steer}};
  bool near=false,far=false,seen=false;
  for(int i=0;i<310;++i){
    f.car=basic(dyn);
    if(i==reveal){
      auto measured=pair;
      for(auto& b:measured)b.ahead-=1.15f;
      for(int j=0;j<points;++j){
        auto& r=f.ref[j];r.yaw=2.647f+std::min(.47f,.06f*j);
        r.wall_hi=.45f+.05f*j;r.wall_lo=j>12?-.51f:-1.25f;
      }
      OfflineSnapshot::patch(map,pair,true);
      auto stale=measured;
      stale.back().fresh=false;
      auto probe=bend;
      probe.observe(f,stale,2.+.01*i);
      check(probe.awaiting_exit(2.+.01*i),"a stale second observation cannot commit the crossing");
      seen=bend.observe(f,measured,2.+.01*i);
    }
    auto u=bend.follow(f.car,map,2.+.01*i,dyn.z[6],prev,3.25f);
    if(footprint(map,f.car,.04f) || gym_front_blocked(map,f.car,.025f))return false;
    if(fabsf(f.car.x+1.985f)<.04f && f.car.y>-3.66f)near=true;
    if(fabsf(f.car.x+2.998f)<.04f && f.car.y<-4.36f)far=true;
    if(near && far && seen)return true;
    if(u.speed<=0)break;
    dyn=physics_step(dyn,u,Vehicle{});
    prev=u;
  }
  return false;
}

// A fast, nearly transverse approach from the inside of a turn. An
// unmeasured second return used to prompt a sharp outward hook. A late
// reversal then left the steering saturated at the outside wall.
// late_reversal 함수는 KN_Yeon 담당 (Git 이력 기준)
static void late_reversal(const char* yaml){
  Frame f;
  f.car={-1.0791f,-5.16986f,1.07365f,3.6221f,.00266f,-.5f};
  f.brake=8.35f;f.slip=.03362f;f.offset=.5286f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.x=-1.518f-(i-13)*f.spacing;r.y=-3.925f;
    r.yaw=clamp(1.6631f+.096f*i,1.6631f,3.13f);
    r.wall_lo=-clamp(.68f+.13f*(21-i),.52f,2.10f);
    r.wall_hi=.44f+.07f*std::max(0,i-10);
  }
  std::vector<MeasuredBlock> first={{{-1.48848f,-3.89089f,.3049f},1.611f,-.0855f,2.9321f,0,true}};
  Memory map(yaml);
  OfflineSnapshot::patch(map,first,true);
  for(float rate:{-1.4f,-.9f,-.5f,-.3f,0.f,.2f}){
    Chicane bend;
    f.car.yaw_rate=rate;
    check(bend.observe(f,first,2.),"recognize an acute entry with a hidden exit");
    const Control prev{-.09793f,2.10625f};
    const auto u=bend.follow(f.car,map,2.,f.slip,prev,3.25f);
    check(!u.speed || u.steer>=0,"reject unstable outward hook on a fast blind entry");
  }
}

// A slower car can still spend the entire entry slewing away from
// the bend and back again. This is a one-face LiDAR observation.
// loaded_wheel 함수는 KN_Yeon 담당 (Git 이력 기준)
static void loaded_wheel(const char* yaml){
  Frame f;
  f.car={-.71673f,-5.05324f,1.15328f,2.48392f,.22536f,.7661f};
  f.brake=8.35f;f.slip=.0302f;f.offset=.1557f;
  for(int i=0;i<points;++i){
    auto& r=f.ref[i];
    r.x=-1.4685f-(i-12)*f.spacing;r.y=-3.9284f;
    r.yaw=clamp(1.7005f+.103f*i,1.70f,3.13f);
    r.wall_lo=-clamp(.66f+.09f*(20-i),.56f,2.20f);
    r.wall_hi=.44f+.069f*std::max(0,i-8);
  }
  std::vector<MeasuredBlock> first={{{-1.48524f,-3.99522f,.29894f},1.51f,.0159f,2.9321f,0,true}};
  Memory map(yaml);
  OfflineSnapshot::patch(map,first,true);
  for(float rate:{.20f,.45f,.76f,1.06f,1.30f}){
    Chicane bend;f.car.yaw_rate=rate;
    check(bend.observe(f,first,2.),"detect transverse entry while already steering");
    const auto u=bend.follow(f.car,map,2.,f.slip,{.16f,3.f},3.25f);
    check(!u.speed || u.steer>=0,"preserve wheel response at an occluded bend below 2.8 m/s");
  }
}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  check(argc==2,"map path");
  for(float side:{-1.f,1.f})rejoin(argv[1],side);
  loaded_wheel(argv[1]);
  late_reversal(argv[1]);
  for(int phase:{0,18,39,112,113})braking_pair(argv[1],phase);
  crest_pair(argv[1],0,true,false,true);
  crest_pair(argv[1],3,true,true);
  for(int phase:{0,3,8})crest_pair(argv[1],phase,false);
  for(int phase:{0,3,8,12})crest_pair(argv[1],phase);
  oblique_approach(argv[1],true);
  oblique_approach(argv[1],false);
  uncertain_apex(argv[1]);
  outer_lane(argv[1]);
  before_bend(argv[1]);
  direct_inside(argv[1]);
  exercise(argv[1],1.f);
  exercise(argv[1],-1.f);
  for(int i=0;i<=4;++i)off_center(argv[1],i);
  for(bool prompt:{false,true})for(int delay:{45,55,65,70,75,80})
    for(int shift=-2;shift<=2;++shift)
      check(occluded_gap(argv[1],delay,prompt,shift),"commit measured exit after delayed visibility");
  blind_entry(argv[1]);
  inside_turn(argv[1]);
  narrow_entry(argv[1]);
  shallow_entry(argv[1],-.025f);
  shallow_entry(argv[1],-.095f);
  open_chord(1.f);
  open_chord(-1.f);
  retain_approach(argv[1]);
  exit_pair(argv[1],true);
  exit_pair(argv[1],false);
  delayed_edge(argv[1],false,0,true);
  for(int phase=0;phase<=3;++phase){
    delayed_edge(argv[1],false,phase);
    delayed_edge(argv[1],true,phase);
  }
}
