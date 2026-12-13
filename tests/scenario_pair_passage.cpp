#include "el/bend_passage.hpp"
#include "el/passage_dynamics.hpp"
#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using namespace el::scenario;
// check 함수는 KN_Yeon 담당 (Git 이력 기준)
void check(bool condition,const char* msg){if(!condition)throw std::runtime_error(msg);}

// A spatial planning step must predict the heading and velocity direction of
// the simulated centre of mass, including the initial yaw rate and sideslip.
// check_passage_dynamics 함수는 KN_Yeon 담당 (Git 이력 기준)
void check_passage_dynamics(){
  for(float steer:{-.35f,0.f,.35f}){
    el::DynamicState car{};
    car.z[2]=steer;car.z[3]=2.35f;car.z[5]=.18f;car.z[6]=.04f;
    car.delay[0]=car.delay[1]=steer;
    const auto predicted=PassageDynamics(car.z[3],car.z[3]*.1f).step(car.z[5],car.z[6],steer);
    for(int i=0;i<10;++i)car=el::physics_step(car,{steer,car.z[3]},el::Vehicle{});
    check(fabsf(predicted.rate-car.z[5])<.004f,"passage yaw rate");
    check(fabsf(predicted.slip-car.z[6])<.001f,"passage slip");
    check(fabsf(predicted.turn-car.z[4])<.001f,"passage heading");
  }
}

// A scan-derived occupancy snapshot, measured boxes and a freshly replanned
// Hybrid A* path at a fixed bag timestamp. Simulator box poses are not inputs.
// replay 함수는 KN_Yeon 담당 (Git 이력 기준)
void replay(const char* file,bool expect_pair){
  nlohmann::json data;std::ifstream input(file);input>>data;
  Frame f;const auto& car=data.at("car");f.car={car[0],car[1],car[2],car[3],car[4],car[5]};
  const auto& v=data.at("frame");
  f.spacing=v[0];f.offset=v[1];f.slope=v[2];f.cap=v[3];f.lateral_accel=v[4];f.accel=v[5];f.brake=v[6];
  const auto& meta=data.at("path");Path nominal;
  nominal.candidate=meta[0];nominal.cost=meta[1];nominal.passage_reserve=meta[2];
  for(int i=0;i<points;++i){
    const auto& r=data.at("rows").at(i);f.ref[i]={r[0],r[1],r[2],r[3],r[4],r[5],r[6]};
    const auto& p=data.at("points").at(i);nominal.p[i]={p[0],p[1],p[2],p[3],p[4],p[5]};
  }
  std::vector<MeasuredBlock> boxes;
  for(const auto& b:data.at("blocks"))boxes.push_back({{b[0],b[1],b[2]},b[3],b[4],b[5],b[6],b[7]});
  std::vector<uint8_t> cells;
  for(int run:data.at("runs"))cells.insert(cells.end(),run/3,uint8_t(run%3));
  const auto& g=data.at("grid");MapView map{cells.data(),g[0],g[1],g[2],g[3],g[4]};
  check(cells.size()==size_t(map.width)*map.height,"snapshot extent");
  if(data.contains("prior")){
    f.slip=data.at("slip");
    Path prior;
    for(int i=0;i<points;++i){
      const auto& p=data.at("prior").at(i);prior.p[i]={p[0],p[1],p[2],p[3],p[4],p[5]};
    }
    std::vector<PassPreference> preferences;
    for(const auto& p:data.at("preferences"))preferences.push_back({p[0],p[1],p[2],p[3],p[4]});
    PassageField field(map,f,preferences);
    const auto chosen=select_bend_passage(f,map,field,boxes,nominal,false,&prior);
    const auto& box=boxes.at(data.at("block_index").get<size_t>());
    const auto before=pair_passage::crossing(nominal,box.box.x,box.box.y,box.yaw);
    const auto after=pair_passage::crossing(chosen,box.box.x,box.box.y,box.yaw);
    check(chosen.candidate==bend_candidate && before.end && after.end,"reachable fresh entry");
    check(after.lateral*data.at("side").get<int>()>.3f && before.lateral*after.lateral<0,"correct entry side");
    check(hypotf(chosen.p[0].x-f.car.x,chosen.p[0].y-f.car.y)<1e-4f,"entry must start at measured axle");
    return;
  }
  PassageField field(map,f);
  const auto chosen=select_pair_passage(f,map,field,boxes,nominal);
  check(chosen.candidate==(expect_pair?pair_candidate:nominal.candidate),"bag decision");
  if(expect_pair){
    const auto& goal=f.ref[int(ceilf((boxes[1].ahead+1.25f)/f.spacing))];
    const MeasuredBlock* pair[]={&boxes[0],&boxes[1]};
    for(const Path* path:{static_cast<const Path*>(&nominal),&chosen}){
      const auto end=pair_passage::crossing(*path,goal.x,goal.y,goal.yaw);
      const auto s=pair_passage::measure(*path,end,f,field,pair);
      std::cout<<"candidate "<<path->candidate<<" predicted seconds "<<s.time<<" second box gap "<<s.box[1]<<" m\n";
    }
  }
}
// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  {
    Frame f;
    for(auto& r:f.ref){r.wall_lo=-1.45f;r.wall_hi=1.35f;}
    check(fabsf(bend_approach_limit(f,12)-2.8f)<.001f,"wide bend approach");
    f.ref[19].wall_lo=-.4f;
    check(fabsf(bend_approach_limit(f,12)-2.05f)<.001f,"narrow exit constrains entry");
    check(fabsf(bend_approach_limit(f,points-1)-2.8f)<.001f,"clipped observation horizon");
  }
  check(bend_passage_limit(0.f,.09f)==1.65f,"narrow gate retains base speed");
  check(bend_passage_limit(1.3f,.3f)==1.65f,"steering saturation retains base speed");
  check(fabsf(bend_passage_limit(.3f,.25f)-2.35f)<.001f,"wide passage allows a speed trial");
  check(bend_passage_limit(.9f,.2f)==bend_passage_limit(-.9f,.2f),"symmetric corner limits");

  // A route may accelerate between boxes only if it crosses both and
  // leaves sufficient space for the rear to clear the last obstacle.
  {
    Path path{};
    for(int j=0;j<points;++j){path.p[j].x=path.p[j].s=.12f*j;}
    BendGates gates{{1.f,.6f,0.f,0,.24f},{2.5f,-.6f,0.f,0,.42f}};
    check(locate_bend_gates(path,gates),"two crossings and last exit");
    check(!bend_entry_room(gates,1.05f),"hold passage speed at first gate");
    check(bend_entry_room(gates,1.75f),"reassess speed between gates");
    gates.back().x=path.p[points-1].x-.2f;
    check(!locate_bend_gates(path,gates),"insufficient exit beyond second gate");
  }

  for(int side:{-1,1}){
    Frame bend;
    check(bend_exit(bend,1.f)<0,"straight has no common bend exit");
    for(int i=0;i<points;++i)bend.ref[i].yaw=side*.04f*std::min(i,20);
    check(bend_exit(bend,1.f)<0,"one bend has no reversal");
    for(int i=21;i<points;++i)bend.ref[i].yaw=side*(.8f-.04f*(i-20));
    check(bend_exit(bend,1.f)>26,"finish must follow the reversal");
    PassageGate gate{0,0,1,0,side};
    check(gate.allows(0,side*.3f) && !gate.allows(0,-side*.3f),"first box side");
  }
  {
    Frame f;f.car.v=2.f;
    std::vector<uint8_t> cells(220*100,Free);
    MapView map{cells.data(),220,100,.04f,-1.f,-2.f};
    Path path;
    for(int i=0;i<points;++i){
      f.ref[i]={i*f.spacing,0,0,-1,1,-1,1};
      path.p[i].x=path.p[i].s=i*f.spacing;path.p[i].speed=2.f;
    }
    check(reachable_entry(f,map,PassageField(map,f),path,2.f,2.f),"reachable clear entry");
    for(int y=45;y<=55;++y)cells[y*map.width+50]=Occupied;
    check(!reachable_entry(f,map,PassageField(map,f),path,2.f,2.f),"occupied stopping corridor");
  }
  {
    Frame f;
    Path path;
    for(int i=0;i<points;++i)path.p[i].x=path.p[i].s=i*f.spacing;
    std::vector<MeasuredBlock> blocks;
    for(float station:{2.8f,1.4f,-.2f}){
      MeasuredBlock b{};b.box.x=b.ahead=station;blocks.push_back(b);
    }
    check(fabsf(first_pass_station(path,blocks)-1.4f)<1e-4f,"refresh tight plan at first forward obstacle");
    check(!sharp_obstacle_turn(f,1.4f),"straight approach keeps cruise envelope");
    for(int i=0;i<points;++i)f.ref[i].yaw=.9f*i*f.spacing;
    check(sharp_obstacle_turn(f,1.4f),"reserve actuation distance through obstacle turn");
  }
  for(int side:{-1,1}){
    Frame f;
    for(auto& r:f.ref){r.wall_hi=side>0?1.1f:.77f;r.wall_lo=side<0?-1.1f:-.77f;}
    std::vector<MeasuredBlock> blocks={{{2.f,0,.3f},2.f,0,0,0,true},{{1.f,0,.3f},1.f,0,0,0,true}};
    std::vector<PassPreference> preference;
    guide_short_pair(f,blocks,preference);
    check(preference.size()==2 && preference[0].bias*side>0 && preference[1].bias*side>0,"continuous corridor");
    preference.clear();
    blocks[0].fresh=false;
    guide_short_pair(f,blocks,preference);
    check(preference.empty(),"no commitment to a stale second box");
    blocks[0].fresh=true;
    f.ref[12].wall_hi=.72f;f.ref[12].wall_lo=-.72f;
    guide_short_pair(f,blocks,preference);
    check(preference.empty(),"narrow section breaks pair guidance");
  }
  for(int sign:{-1,1}){
    Frame f;
    for(int j=0;j<points;++j){
      auto& r=f.ref[j];r.wall_hi=sign<0?1.3f:.55f;r.wall_lo=sign<0?-.55f:-1.3f;
      r.yaw=sign*.10f*j;
    }
    std::vector<MeasuredBlock> blocks={{{2.f,0,.3f},2.f,0,0,0,true}};
    std::vector<PassPreference> preferences;
    guide_turn_exit(f,blocks,preferences);
    check(preferences.size()==1 && preferences[0].bias*sign<0,"room to turn outside a confirmed gate");
    preferences.clear();
    for(auto& r:f.ref){r.wall_hi=1.35f;r.wall_lo=-1.35f;}
    guide_turn_exit(f,blocks,preferences);
    check(preferences.empty(),"wide exit permits both sides");
    if(sign<0)f.ref[13].wall_lo=-.55f;
    else f.ref[13].wall_hi=.55f;
    guide_turn_exit(f,blocks,preferences);
    check(preferences.size()==1 && preferences[0].bias*sign<0,"wall tip before wide crossing");
    preferences.clear();
    blocks[0].fresh=false;
    guide_turn_exit(f,blocks,preferences);
    check(preferences.empty(),"discard stale turn exit");
    blocks[0].fresh=true;
    for(auto& r:f.ref){r.wall_hi=1.35f;r.wall_lo=-1.35f;}
    if(sign<0)f.ref[20].wall_hi=.55f;
    else f.ref[20].wall_lo=-.55f;
    guide_turn_exit(f,blocks,preferences);
    check(preferences.size()==2 && preferences[0].bias*sign>0 && preferences[1].bias*sign>0,
          "prepare the inside lane when the exit narrows outside");
    preferences.clear();
    f.ref[16].wall_hi=.6f;f.ref[16].wall_lo=-.6f;
    guide_turn_exit(f,blocks,preferences);
    check(preferences.empty(),"do not infer room when both sides are narrow");
  }
  check_passage_dynamics();
  {
    Frame f;
    std::vector<MeasuredBlock> blocks={{{2.5f,0,.3f},2.5f,0,0,0,true},{{1,0,.3f},1,0,0,0,true}};
    std::vector<PassPreference> sides={{1,0,1,0,4},{2.5f,0,1,0,-2}};
    check(!outside_entry(f,blocks,sides),"no outside setup on straight");
    for(auto& r:f.ref)r.yaw=1.15f;
    check(outside_entry(f,blocks,sides)==&blocks[0],"use course order and look beyond a tight measured pair");
    blocks[0].fresh=false;
    check(!outside_entry(f,blocks,sides),"do not commit to a stale exit");
    blocks[0].fresh=true;
    sides[0].bias=-4;
    check(!outside_entry(f,blocks,sides),"skip same-side pair");
    sides[1].bias=2;
    for(auto& r:f.ref)r.yaw=-1.15f;
    check(outside_entry(f,blocks,sides)==&blocks[0],"mirrored outside setup");
    blocks.push_back({{1.5f,0,.3f},1.5f,0,0,0,true});
    check(!outside_entry(f,blocks,sides),"a measured box cannot be skipped");
  }
  check(argc==5,"expected four bag fixtures");replay(argv[1],true);
  for(int i=2;i<argc;++i)replay(argv[i],false);
  for(int side:{-1,1}){
    Frame f;f.car.y=f.offset=.66f*side;f.car.v=2.4f;f.cap=3.25f;
    std::vector<uint8_t> cells(240*140,Free);
    MapView map{cells.data(),240,140,.04f,-1.2f,-2.8f};
    std::vector<MeasuredBlock> boxes={{{0,0,.30f},0,0,0,side,true},{{3.8f,0,.30f},3.8f,0,0,0,true}};
    Path nominal;nominal.candidate=candidates+1;nominal.cost=10;nominal.passage_reserve=.075f;
    for(int i=0;i<points;++i){
      const float x=i*f.spacing;
      f.ref[i]={x,0,0,-1.7f,1.7f,-1.9f,1.9f};
      auto& p=nominal.p[i];p.x=x;
      const float t=el::clamp((x-.5f)/2.8f,0.f,1.f),wave=sinf(3.14159f*t);
      p.y=side*(.66f-.58f*wave*wave);p.yaw=atanf(-side*.58f*3.14159f/2.8f*sinf(2*3.14159f*t));
      if(i){const auto& prev=nominal.p[i-1];p.s=prev.s+hypotf(p.x-prev.x,p.y-prev.y);}
    }
    for(int i=0;i<points;++i){
      auto& p=nominal.p[i];const auto& a=nominal.p[std::max(0,i-1)];const auto& b=nominal.p[std::min(points-1,i+1)];
      p.kappa=el::wrap(b.yaw-a.yaw)/(b.s-a.s);p.speed=fminf(f.cap,sqrtf(f.lateral_accel/fmaxf(.01f,fabsf(p.kappa))));
    }
    nominal.p[points-1].speed=0;
    for(int i=points-2;i>=0;--i){auto& p=nominal.p[i];const auto& q=nominal.p[i+1];
      p.speed=fminf(p.speed,sqrtf(q.speed*q.speed+2*f.brake*(q.s-p.s)));}
    auto strip=[&](float x0,float x1,float y0,float y1,uint8_t value){
      for(int j=0;j<map.height;++j)for(int i=0;i<map.width;++i){
        float x=map.x0+(i+.5f)*map.resolution,y=map.y0+(j+.5f)*map.resolution;
        if(x>=x0 && x<=x1 && y>=y0 && y<=y1)cells[j*map.width+i]=value;
      }
    };
    for(const auto& b:boxes)strip(b.box.x-.15f,b.box.x+.15f,-.15f,.15f,Occupied);
    auto choose=[&](){PassageField field(map,f);return select_pair_passage(f,map,field,boxes,nominal);};
    check(choose().candidate==pair_candidate,"open same-side passage");
    auto second=boxes.back();boxes.pop_back();
    check(choose().candidate==nominal.candidate,"single observation");
    boxes.push_back(second);boxes.back().fresh=false;
    check(choose().candidate==nominal.candidate,"stale second obstacle");
    boxes.back().fresh=true;std::reverse(boxes.begin(),boxes.end());
    check(choose().candidate==pair_candidate,"detection order");
    auto original=nominal;nominal=choose();nominal.candidate=candidates+1;
    check(choose().candidate==nominal.candidate,"same time should retain nominal");
    nominal=original;
    strip(1.9f,2.1f,.35f*side-.34f,.35f*side+.34f,Unknown);
    check(choose().candidate==nominal.candidate,"unobserved middle corridor");
    strip(1.9f,2.1f,.35f*side-.34f,.35f*side+.34f,Occupied);
    check(choose().candidate==nominal.candidate,"blocked middle corridor");
  }
  std::cout<<"pair passage regressions passed\n";
}
