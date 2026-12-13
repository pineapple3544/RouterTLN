#include "el/scenario_driver.hpp"
#include "el/tracker_clearance.hpp"
#include "el/pace_reference.hpp"
#include "el/path_residual.hpp"
#include "el/path_reuse_capture.hpp"
#include <deque>
#include "el/scenario_visibility.hpp"
#include "el/scenario_guide.hpp"
#include "el/scenario_motion_search.hpp"
#include "el/passage_search.hpp"
#include "el/bend_passage.hpp"
#include "el/chicane.hpp"
#include "el/bend_reference.hpp"
#include "el/scan_filter.hpp"
#include "el/avoid_corridor.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <stdexcept>
#include <limits>
#include <nlohmann/json.hpp>
namespace el::scenario {
namespace {
using Clock=std::chrono::steady_clock;
// seconds 함수는 KN_Yeon 담당 (Git 이력 기준)
double seconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
// load_values 함수는 KN_Yeon 담당 (Git 이력 기준)
template<size_t N> void load_values(std::istream& f,std::array<float,N>& a){for(auto& v:a)if(!(f>>v)||!std::isfinite(v))throw std::runtime_error("invalid RCN weights");}
// layer 함수는 KN_Yeon 담당 (Git 이력 기준)
template<size_t O,size_t I> std::array<float,O> layer(const std::array<float,I>& x,const std::array<float,O*I>& w,const std::array<float,O>& b,bool relu){
  std::array<float,O> out{};for(size_t i=0;i<O;++i){float y=b[i];for(size_t j=0;j<I;++j)y+=w[i*I+j]*x[j];out[i]=relu?fmaxf(0.f,y):tanhf(y);}return out;
}
// The track normal can pass beside a wall tip at the entry to a bend.
// passage_room 함수는 KN_Yeon 담당 (Git 이력 기준)
Width passage_room(const Memory& memory,const MapView& grid,float x,float y,
                   float tx,float ty,float radius,float left,float right){
  const float cell=grid.resolution;
  const float cx=grid.x0+(floorf((x-grid.x0)/cell)+.5f)*cell;
  const float cy=grid.y0+(floorf((y-grid.y0)/cell)+.5f)*cell;
  const int n=int(ceilf(radius/cell));
  for(int i=-n;i<=n;++i)for(int j=-n;j<=n;++j){
    const float wx=cx+j*cell,wy=cy+i*cell,dx=wx-x,dy=wy-y;
    const float sq=dx*dx+dy*dy;
    if(sq>radius*radius || !memory.static_blocked(wx,wy))continue;
    const float lat=tx*dy-ty*dx;
    if(lat*lat<.04f*sq)continue;
    const float gap=fmaxf(0.f,sqrtf(sq)-.71f*cell);
    if(lat>0)left=fminf(left,gap);else right=fminf(right,gap);
  }
  return {-right,left};
}
// frame_for 함수는 KN_Yeon 담당 (Git 이력 기준)
Frame frame_for(const Track& t,const std::vector<Width>& widths,const State& car,float cap,const Settings& cfg,float spacing=station_step){
  Frame f;f.spacing=spacing;f.car=car;f.cap=cap;f.lateral_accel=cfg.lateral_accel;f.accel=cfg.accel;f.brake=cfg.brake;
  int n=int(t.points.size()),near=t.closest(car),idx=near;float fraction=0,best=INFINITY;
  for(int di=-2;di<=2;++di){
    int j=(near+n+di)%n;auto a=t.points[j],b=t.points[(j+1)%n];
    float dx=b.x-a.x,dy=b.y-a.y,q=clamp(((car.x-a.x)*dx+(car.y-a.y)*dy)/fmaxf(1.e-8f,dx*dx+dy*dy),0,1);
    float dist=hypotf(car.x-a.x-q*dx,car.y-a.y-q*dy);
    if(dist<best){best=dist;idx=j;fraction=q;}
  }
  auto segment=[&](int j){auto a=t.points[j],b=t.points[(j+1)%n];return fmaxf(.001f,hypotf(b.x-a.x,b.y-a.y));};
  float remaining=fraction*segment(idx);
  const float length=t.points.back().s+segment(n-1);
  f.station=cyclic_station(t.points[idx].s+remaining,length);
  for(int i=0;i<points;++i){
    while(remaining>segment(idx)){remaining-=segment(idx);idx=(idx+1)%n;}
    int j=(idx+1)%n;auto a=t.points[idx],b=t.points[j];float q=remaining/segment(idx);
    float yaw=wrap(a.yaw+q*wrap(b.yaw-a.yaw));
    float wl=widths[idx].lo*(1-q)+q*widths[j].lo,wh=widths[idx].hi*(1-q)+q*widths[j].hi;
    f.ref[i]={a.x+q*(b.x-a.x),a.y+q*(b.y-a.y),yaw,wl+.19f,wh-.19f,wl,wh};
    remaining+=spacing;
  }
  const auto& r=f.ref[0];f.offset=-sinf(r.yaw)*(car.x-r.x)+cosf(r.yaw)*(car.y-r.y);
  f.slope=clamp(tanf(clamp(wrap(car.yaw-r.yaw),-.8f,.8f)),-1.f,1.f);
  return f;
}
// atlas_for 함수는 KN_Yeon 담당 (Git 이력 기준)
VisibilityAtlas atlas_for(const Track& t,const Memory& m,const std::vector<Width>& widths,const Settings& cfg){
  VisibilityAtlas a;if(!cfg.visibility_enabled||cfg.optional_budget_ms<=0)return a;
  std::vector<uint8_t> cells;MapView map;
  m.copy_static_map(cells,map.width,map.height,map.resolution,map.x0,map.y0);map.data=cells.data();
  std::vector<VisibilityRow> rows;rows.reserve(t.points.size());
  for(size_t i=0;i<t.points.size();++i){
    const auto& p=t.points[i];const auto w=widths[i];
    rows.push_back({{p.x,p.y,p.yaw,w.lo+.19f,w.hi-.19f,w.lo,w.hi},p.s});
  }
  const float length=t.points.back().s+hypotf(t.points.back().x-t.points.front().x,t.points.back().y-t.points.front().y);
  const SensorGeometry sensor{};
  const float lookback=cfg.hybrid_control && cfg.residual_checkpoint.empty()?
    fminf(sensor.range,stopping_distance(tracker_cruise_cap,cfg.brake)+tracker_cruise_cap*cfg.request_period):8.f;
  a.build(rows,length,map,vehicle_probe,cfg.position_step,sensor,cfg.assume_passable,lookback);
  return a;
}
// append_pairs 함수는 KN_Yeon 담당 (Git 이력 기준)
void append_pairs(std::vector<VisibilityRank>& jobs){
  const size_t singles=jobs.size();int pairs=0;
  for(size_t i=0;i<std::min<size_t>(singles,18)&&pairs<12;++i){
    if(!jobs[i].nominal)continue;
    for(size_t j=i+1;j<singles&&pairs<12;++j){
      if(!jobs[j].nominal)continue;
      const float gap=fabsf(jobs[i].ahead-jobs[j].ahead);
      if(gap<.65f||gap>2.5f)continue;
      auto a=jobs[i].hypothesis.boxes[0],b=jobs[j].hypothesis.boxes[0];
      if(hypotf(a.x-b.x,a.y-b.y)<.65f)continue;
      auto r=jobs[i];r.hypothesis.count=2;r.hypothesis.boxes[1]=b;
      if(jobs[j].ahead<r.ahead){r.hypothesis.boxes[0]=b;r.hypothesis.boxes[1]=a;}
      r.ahead=fminf(jobs[i].ahead,jobs[j].ahead);
      r.lead=fminf(jobs[i].lead,jobs[j].lead);
      r.slack=fminf(jobs[i].slack,jobs[j].slack);r.eta=fminf(jobs[i].eta,jobs[j].eta);
      r.priority=fminf(jobs[i].priority,jobs[j].priority)+.40f;
      jobs.push_back(r);++pairs;break;
    }
  }
}
// generate 함수는 KN_Yeon 담당 (Git 이력 기준)
std::vector<Hypothesis> generate(const Frame& f,MapView map,const Settings& cfg){
  std::vector<Hypothesis> out(1); // Actual observations always receive the first batch.
  auto add=[&](float size,int stride,bool refine){
    const float rad=.707107f*size;
    for(int i=10;i<points-4;i+=stride){
      const auto& r=f.ref[i];float lo=r.wall_lo+rad,hi=r.wall_hi-rad;if(lo>hi)continue;
      float width=hi-lo;
      int columns=std::min(9,std::max(1,int(ceilf(width/cfg.position_step))+1));
      if(refine&&width<.5f)columns=std::max(columns,5);
      for(int k=0;k<columns;++k){
        float d=columns==1?.5f*(lo+hi):lo+width*k/(columns-1);
        // Only prune impossible-pass placements if the generator contract is verified.
        if(cfg.assume_passable&&fmaxf(d-rad-r.wall_lo,r.wall_hi-d-rad)<.2032f)continue;
        float x=r.x-sinf(r.yaw)*d,y=r.y+cosf(r.yaw)*d;
        if(map.cell(x,y)!=Unknown)continue;
        bool hit=false;for(int a=-1;a<=1;++a)for(int b=-1;b<=1;++b)
          if(map.cell(x+a*rad*.7f,y+b*rad*.7f)==Occupied)hit=true;
        if(hit)continue;
        Hypothesis h;h.count=1;h.boxes[0]={x,y,size};out.push_back(h);
        if(out.size()>=120)return;
      }
    }
  };
  add(vehicle_probe,6,false);
  // Primary size and imminent positions first; other sizes spend only optional budget.
  for(float size:{.65f*vehicle_probe,1.4f*vehicle_probe})add(size,6,size<vehicle_probe);
  const size_t singles=out.size();
  for(size_t a=1;a<singles&&out.size()<144;++a){
    if(fabsf(out[a].boxes[0].size-vehicle_probe)>.001f)continue;
    for(size_t b=a+1;b<singles&&out.size()<144;++b){
      auto x=out[a].boxes[0],y=out[b].boxes[0];
      float dist=hypotf(x.x-y.x,x.y-y.y);
      if(fabsf(y.size-vehicle_probe)>.001f||dist<.65f||dist>2.5f)continue;
      Hypothesis h;h.count=2;h.boxes[0]=x;h.boxes[1]=y;out.push_back(h);break;
    }
  }
  return out;
}
// nearest_path 함수는 KN_Yeon 담당 (Git 이력 기준)
int nearest_path(const Path& p,const State& car){
  int best=-1;float dist=INFINITY;
  for(int i=0;i<points;++i){
    float d=hypotf(car.x-p.p[i].x,car.y-p.p[i].y);
    if(d<dist&&fabsf(wrap(car.yaw-p.p[i].yaw))<.65f){dist=d;best=i;}
  }return dist<=.32f?best:-1;
}
// path_valid 함수는 KN_Yeon 담당 (Git 이력 기준)
bool path_valid(const Path& p,int n,const Memory& m,const State& car){
  if(p.candidate<0||n<0||n>=points-5||p.p[points-1].s-p.p[n].s<.7f)return false;
  if(footprint(m,car,.04f)>.5f)return false;
  for(int i=n;i<points;++i){
    State s{p.p[i].x,p.p[i].y,p.p[i].yaw};
    const float margin=p.recovery_sweep?.04f+.025f*fminf(1.f,(p.p[i].s-p.p[0].s)/.70f):.065f;
    if(footprint(m,s,margin)>.5f||gym_front_blocked(m,s,.02f))return false;
  }return true;
}
// pursuit_steer 함수는 KN_Yeon 담당 (Git 이력 기준)
float pursuit_steer(const Path& path,int near,const State& car,bool tight=false,bool tracker=false){
  int aim=near;
  const float look=tracker?tracker_lookahead(car.v,tight):tight?clamp(.38f+.09f*car.v,.38f,.68f):clamp(.45f+.16f*car.v,.45f,1.f);
  while(aim+1<points && path.p[aim].s-path.p[near].s<look)++aim;
  const float dx=path.p[aim].x-car.x,dy=path.p[aim].y-car.y;
  const float lateral=-sinf(car.yaw)*dx+cosf(car.yaw)*dy;
  return clamp(atan2f(2*.3302f*lateral,fmaxf(.02f,dx*dx+dy*dy)),-.4f,.4f);
}

// Project the delayed axle position onto the path before measuring lookahead.
// delayed_pursuit 함수는 KN_Yeon 담당 (Git 이력 기준)
float delayed_pursuit(const Path& path,int near,const State& car,bool tight,Control previous,float slip,bool compensate=false){
  DynamicState dyn{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},
                   {previous.steer,previous.steer}};
  for(int i=0;i<4;++i)dyn=physics_step(dyn,previous,Vehicle{});
  State axle=basic(dyn);
  if(compensate)axle.yaw+=.72f*clamp(dyn.z[6],-.22f,.22f);
  int j=std::max(0,near-1);
  float fraction=0;
  for(;j<points-1;++j){
    const auto& a=path.p[j];const auto& b=path.p[j+1];
    const float dx=b.x-a.x,dy=b.y-a.y,ds=dx*dx+dy*dy;
    if(ds<1.e-7f)continue;
    fraction=((axle.x-a.x)*dx+(axle.y-a.y)*dy)/ds;
    if(fraction<1.f)break;
  }
  j=std::min(j,points-2);
  const float look=compensate?.53f+.16f*axle.v:tracker_lookahead(axle.v,tight);
  const float aim=path.p[j].s+clamp(fraction,0.f,1.f)*(path.p[j+1].s-path.p[j].s)+look;
  while(j<points-2 && path.p[j+1].s<aim)++j;
  const auto& a=path.p[j];const auto& b=path.p[j+1];
  const float q=clamp((aim-a.s)/fmaxf(.001f,b.s-a.s),0.f,1.f);
  const float dx=a.x+q*(b.x-a.x)-axle.x,dy=a.y+q*(b.y-a.y)-axle.y;
  return clamp(atan2f(.6604f*(-sinf(axle.yaw)*dx+cosf(axle.yaw)*dy),fmaxf(.02f,dx*dx+dy*dy)),-.4f,.4f);
}

// Short single-track rollout for the steering servo. A change in drive
// load shifts grip between the two axles; minimize course and yaw-rate
// errors using the same delayed steering request that will be issued.
// settle_reference 함수는 KN_Yeon 담당
float settle_reference(const Frame& frame,Control previous,float slip,float steer,float speed){
  const State& car=frame.car;
  if(car.v<3.8f || speed<2.5f)return steer;
  DynamicState start{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},
                     {previous.steer,previous.steer}};
  start=physics_step(start,previous,Vehicle{});
  float best=INFINITY,choice=steer;
  for(float delta:{0.f,.016f,-.016f,.032f,-.032f,.05f,-.05f,.08f,-.08f,.12f,-.12f,.17f,-.17f}){
    Control candidate{clamp(steer+delta,-.4f,.4f),speed};
    candidate.speed=fminf(speed,race_steering_cap(candidate.steer,frame.lateral_accel));
    DynamicState dyn=start;
    int j=0;
    float cost=.42f*delta*delta+.16f*(candidate.steer-previous.steer)*(candidate.steer-previous.steer);
    cost+=.004f*(speed-candidate.speed)*(speed-candidate.speed);
    for(int tick=1;tick<=18;++tick){
      dyn=physics_step(dyn,candidate,Vehicle{});
      if(tick!=10 && tick!=18)continue;
      const auto* z=dyn.z;
      while(j+2<points){
        const auto& b=frame.ref[j+1];
        if((z[0]-b.x)*cosf(b.yaw)+(z[1]-b.y)*sinf(b.yaw)<0.f)break;
        ++j;
      }
      const auto& a=frame.ref[j];const auto& b=frame.ref[j+1];
      const float cs=cosf(a.yaw),sn=sinf(a.yaw);
      const float along=(z[0]-a.x)*cs+(z[1]-a.y)*sn;
      const float e=(z[1]-a.y)*cs-(z[0]-a.x)*sn;
      const float k=wrap(b.yaw-a.yaw)/frame.spacing;
      const float course=wrap(z[4]+z[6]-a.yaw-k*along);
      const float rate=z[5]-z[3]*k+2.8f*course+1.9f*e;
      const float pred=e+.85f*course;
      const float excess=fmaxf(0.f,fabsf(z[6])-.13f);
      cost+=(tick==10?.36f:1.f)*(.5f*pred*pred+.6f*course*course+.009f*rate*rate+2.6f*excess*excess);
    }
    if(cost<best){best=cost;choice=candidate.steer;}
  }
  return choice;
}

// Follow a continuous reference on a clear, observed part of the track.
// Offsets from successive short lattice solutions can otherwise reverse
// the steering correction on an open bend.
// reference_command 함수는 KN_Yeon 담당 (Git 이력 기준)
bool reference_command(const Frame& frame,const Memory& map,Control previous,float slip,float setup,
                       double stamp,Action& out){
  const State& car=frame.car;
  if(fabsf(frame.offset)>.65f || fabsf(wrap(car.yaw-frame.ref[0].yaw))>.38f)return false;
  Path line;
  float cap=frame.cap,visible=0;
  bool clear=true;
  for(int i=0;i<points;++i){
    const auto& r=frame.ref[i];
    auto& point=line.p[i];
    point.x=r.x;point.y=r.y;point.yaw=r.yaw;point.s=i*frame.spacing;
    if(!clear)continue;
    State pose{r.x,r.y,r.yaw,car.v};
    if(footprint(map,pose,.155f)>.5f || gym_front_blocked(map,pose,.095f) ||
       !observed_front(map,r.x,r.y,r.yaw,stamp)){
      clear=false;
      continue;
    }
    visible=point.s;
    const int lo=std::max(0,i-2),hi=std::min(points-1,i+2);
    const float k=wrap(frame.ref[hi].yaw-frame.ref[lo].yaw)/((hi-lo)*frame.spacing);
    const float sharp=clamp((fabsf(k)-.6f)/.32f,0.f,1.f);
    const float approach=frame.brake*(1.f-.25f*sharp);
    const float v2=frame.lateral_accel*(1.f-.29f*sharp)/fmaxf(.01f,fabsf(k));
    cap=fminf(cap,sqrtf(v2+2*approach*fmaxf(0.f,point.s-(.045f+.073f*sharp)*car.v)));
  }
  if(visible<fmaxf(1.65f,car.v*.32f))return false;
  float steer=delayed_pursuit(line,0,car,false,previous,slip,true);
  const float reserve=frame.brake*.095f;
  cap=fminf(cap,sqrtf(reserve*reserve+2*frame.brake*fmaxf(0.f,visible-.18f))-reserve);
  steer=settle_reference(frame,previous,slip,steer,cap);
  if(setup>0.f){
    const float alignment=delayed_pursuit(line,0,car,false,previous,slip);
    steer+=setup*(alignment-steer);
  }
  cap=fminf(cap,race_steering_cap(steer,frame.lateral_accel));
  out.base=out.command={steer,cap};out.track_envelope=out.tracking_cap=cap;
  auto& guide=out.envelope.guide;
  guide.slip=slip;
  for(int i=0;i<points && i*frame.spacing<=visible;++i)
    guide.xy[guide.count++]={frame.ref[i].x,frame.ref[i].y};
  out.visible_m=visible;out.valid_plan=true;out.reason="scenario_reference";
  return true;
}

// Follow the curvature sequence admitted by the passage search. Interpolate
// around the axle projection before applying heading and cross-track feedback.
// passage_steer 함수는 KN_Yeon 담당 (Git 이력 기준)
float passage_steer(const Path& path,int near,const State& car){
  int j=std::clamp(near,0,points-2);
  const auto& a=path.p[j];const auto& b=path.p[j+1];
  const float dx=b.x-a.x,dy=b.y-a.y;
  const float fraction=clamp(((car.x-a.x)*dx+(car.y-a.y)*dy)/fmaxf(.0001f,dx*dx+dy*dy),-.8f,1.f);
  const float heading=wrap(a.yaw+fraction*wrap(b.yaw-a.yaw));
  const float cross=-(car.x-a.x-fraction*dx)*sinf(heading)+(car.y-a.y-fraction*dy)*cosf(heading);
  const float station=a.s+fraction*(b.s-a.s)+.07f+.055f*car.v;
  while(j<points-2 && path.p[j+1].s<station)++j;
  const auto& u=path.p[j];const auto& v=path.p[j+1];
  const float q=clamp((station-u.s)/fmaxf(.001f,v.s-u.s),0.f,1.f);
  const float feed=atanf(.3302f*(u.kappa+q*(v.kappa-u.kappa)));
  return clamp(feed+.82f*wrap(heading-car.yaw)-atanf(2.2f*cross),-.4f,.4f);
}
// Score the approach with the steering delay and lateral dynamics used by
// the independent guard. Select the command before a wheel or rear corner
// consumes the braking reserve on the next bend.
// track_with_clearance 함수는 KN_Yeon 담당 (Git 이력 기준)
Control track_with_clearance(const Memory& memory,const State& car,const Path& path,int near,
                             Control nominal,float slip,Control committed,bool preview_stop){
  if(car.v<.55f || nominal.speed<.4f)return nominal;
  float best=INFINITY;
  bool best_can_stop=false;
  Control chosen=nominal;
  // A tight path can end against the next box after the usual braking
  // preview. Rank steering by whether its closed-loop continuation clears
  // the bottleneck before committing the front axle to this side.
  const bool narrow=preview_stop && (path.tight_dynamic ||
      (path.candidate>=candidates+1 && path.passage_reserve<.075f));
  const int horizon=narrow?84:45;
  auto evaluate=[&](float vref){
    for(float delta:{0.f,-.07f,.07f,-.15f,.15f,-.26f,.26f,-.40f,.40f}){
      Control first{clamp(nominal.steer+delta,-.4f,.4f),vref};
      DynamicState dyn{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},{committed.steer,committed.steer}};
      float risk=0,error=0,min_margin=.30f;int j=near;bool can_stop=true;
      for(int tick=0;tick<horizon;++tick){
        State pose=basic(dyn);
        while(j+1<points){
          const auto& a=path.p[j];const auto& b=path.p[j+1];
          if((pose.x-.5f*(a.x+b.x))*(b.x-a.x)+(pose.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
          ++j;
        }
        Control u=first;
        if(tick>=(narrow?6:13))
          u.steer=narrow?passage_steer(path,j,pose):pursuit_steer(path,j,pose,true,preview_stop);
        dyn=physics_step(dyn,u,Vehicle{});
        if(tick%3!=2)continue;
        pose=basic(dyn);
        if(!std::isfinite(pose.x)||!std::isfinite(pose.y)||!std::isfinite(pose.yaw)){risk+=1.e4f;break;}
        if(preview_stop && (tick==17 || tick==32) && !stopping_arc_clear(memory,pose)){
          can_stop=false;risk+=26.f;
        }
        float margin=.28f;
        for(float pad:{.055f,.10f,.15f,.21f}){
          if(footprint(memory,pose,pad)>.5f||gym_front_blocked(memory,pose,pad-.025f)){
            margin=pad;break;
          }
        }
        min_margin=fminf(min_margin,margin);
        if(margin<.06f){can_stop=false;risk+=70.f+(horizon-tick);break;}
        risk+=.5f*fmaxf(0.f,.22f-margin);
        const auto& ref=path.p[j];
        const float lateral=-(pose.x-ref.x)*sinf(ref.yaw)+(pose.y-ref.y)*cosf(ref.yaw);
        const float heading=wrap(pose.yaw-ref.yaw);
        error+=narrow?26.f*lateral*lateral+3.f*heading*heading:1.8f*lateral*lateral+.30f*heading*heading;
      }
      const float score=risk+11.f*fmaxf(0.f,.19f-min_margin)+error+
                        .45f*fabsf(first.steer-committed.steer)+.32f*fabsf(delta)+.45f*(nominal.speed-vref);
      if(score<best){
        best=score;chosen=first;best_can_stop=can_stop;
        if(min_margin<=.15f)
          chosen.speed=fminf(chosen.speed,clearance_pace(min_margin,first.steer,can_stop, !preview_stop || narrow));
      }
    }
  };
  evaluate(nominal.speed);
  if(preview_stop && !best_can_stop && nominal.speed>1.4f)
    evaluate(.70f*nominal.speed);
  return chosen;
}

// Compare the connection from the measured pose, including actuator slew.
// This ranks already valid paths. The independent braking guard is still final.
// clear_join_steps 함수는 KN_Yeon 담당 (Git 이력 기준)
int clear_join_steps(const Path& path,int near,const State& car,const Memory& memory){
  constexpr int steps=16;
  const float speed=fmaxf(.8f,car.v);
  const float dt=fminf(.05f,.11f/speed),ds=speed*dt;
  State predicted=car;
  for(int i=0;i<steps;++i){
    const float target=i*dt<.05f?car.steer:pursuit_steer(path,near,predicted,true);
    predicted.steer+=clamp(target-predicted.steer,-3.f*dt,3.f*dt);
    const float turn=ds*tanf(predicted.steer)/.3302f;
    predicted.x+=ds*cosf(predicted.yaw+.5f*turn);
    predicted.y+=ds*sinf(predicted.yaw+.5f*turn);
    predicted.yaw=wrap(predicted.yaw+turn);
    if(footprint(memory,predicted,.065f)>.5f||gym_front_blocked(memory,predicted,.025f))return i;
    while(near+1<points){
      const auto& a=path.p[near];const auto& b=path.p[near+1];
      if(hypotf(predicted.x-a.x,predicted.y-a.y)<=hypotf(predicted.x-b.x,predicted.y-b.y))break;
      ++near;
    }
    if(near==points-1)return i+1;
  }
  return steps;
}
// visible_distance 함수는 KN_Yeon 담당 (Git 이력 기준)
float visible_distance(const Path& p,int n,const Memory& m,double stamp,bool tracker){
  float distance=0;
  for(int i=n+(tracker?1:2);i<points;++i){
    const auto& q=p.p[i];const auto& prev=p.p[i-1];
    if(tracker){
      const int count=int(ceilf((q.s-prev.s)/station_step));
      for(int j=1;j<count;++j){
        const float t=float(j)/count;
        if(!observed_front(m,prev.x+t*(q.x-prev.x),prev.y+t*(q.y-prev.y),
                           prev.yaw+t*wrap(q.yaw-prev.yaw),stamp))return distance;
      }
    }
    if(!observed_front(m,q.x,q.y,q.yaw,stamp))break;
    distance=q.s-p.p[n].s;
  }return distance;
}
// Roll out the steering that the tracker can actually apply. The first target
// picks a side; the second can return to the line or continue past a second box.
struct SeenBox : BoxFit {
  int side=0; // committed pass direction, independent of the fitted size
};
using SeenBoxes=std::vector<SeenBox>;

// Refresh the speed on a connected path using the current scan. The
// original envelope can still contain an entry limit for a box now abeam.
// recover_exit_speed 함수는 KN_Yeon 담당
bool recover_exit_speed(Action& out,const Path& path,int near,const SeenBoxes& boxes,
                        const Frame& frame,const Memory& map,float visible,float slip,double stamp,float entry_limit){
  const State& car=frame.car;
  if(path.recovery_sweep || path.short_horizon || car.v<1.1f || visible<1.60f ||
     fabsf(slip)>.18f || out.command.speed<1.1f || fabsf(out.command.steer)>.35f)return false;
  const float cs=cosf(car.yaw),sn=sinf(car.yaw);
  bool exit=out.obstacle_exit;
  float limit=fminf(frame.cap,entry_limit);
  const float lateral=frame.lateral_accel*1.46f;
  const float delay_speed=frame.brake*.13f;
  limit=std::min({limit,out.tracking_cap,race_steering_cap(out.command.steer,lateral),
                  race_steering_cap(car.steer,lateral),
                  sqrtf(delay_speed*delay_speed+2*frame.brake*fmaxf(0,visible-.18f))-delay_speed,
                  car.v+1.81f});
  BrakeGuide route;
  route.slip=slip;
  for(int j=near;j<points && path.p[j].s-path.p[near].s<=visible;++j){
    const auto& q=path.p[j];
    route.xy[route.count++]={q.x,q.y};
    const int lo=std::max(j-2,near),hi=std::min(j+2,points-1);
    const float k=fabsf(wrap(path.p[hi].yaw-path.p[lo].yaw))/fmaxf(.01f,path.p[hi].s-path.p[lo].s);
    const float room=fmaxf(0,q.s-path.p[near].s-.065f*car.v);
    limit=fminf(limit,sqrtf(lateral/fmaxf(.01f,k)+2*frame.brake*room));
    State pose{q.x,q.y,q.yaw};
    if(footprint(map,pose,.12f)>.5f || gym_front_blocked(map,pose,.065f))
      limit=fminf(limit,sqrtf(3.05f*3.05f+2*frame.brake*fmaxf(0,room-.35f)));
  }
  for(const auto& box:boxes){
    const float dx=box.x-car.x,dy=box.y-car.y;
    const float along=cs*dx+sn*dy,cross=fabsf(cs*dy-sn*dx);
    if(along<.34f && along>-2.4f && cross<1.35f && stamp-box.stamp<.85){
      if(along>-.55f && cross<.71f*box.size+.17f)return false;
      exit=true;
    }
    if(along<-.05f)continue;
    float gap=INFINITY,range=0;
    for(int j=near;j<near+route.count;++j){
      const auto& q=path.p[j];
      const float d=hypotf(box.x-q.x,box.y-q.y);
      if(d<gap){gap=d;range=q.s-path.p[near].s;}
    }
    if(gap>1.f)continue;
    const float reserve=gap-.71f*box.size-.102f;
    const float passing=2.95f+2.75f*clamp((reserve-.065f)/.22f,0.f,1.f);
    const float room=fmaxf(0,range-.53f-.10f*car.v);
    limit=fminf(limit,sqrtf(passing*passing+2*frame.brake*room));
  }
  // A feasible passing path can still diverge from the following bend.
  // Keep steering authority until the body can follow the exit tangent.
  const float displacement=clamp((fabsf(frame.offset)-.38f)/.52f,0.f,1.f);
  const auto& tangent=frame.ref[std::min(points-1,int(1.45f/frame.spacing))];
  const float change=fabsf(wrap(tangent.yaw-car.yaw));
  const float bend=clamp((change-.34f)/.50f,0.f,1.f);
  limit=fminf(limit,frame.cap-(frame.cap-3.23f)*displacement*bend);
  if(!exit && path.tight_dynamic)return false;
  if(route.count<6 || !std::isfinite(limit) || limit<=out.command.speed)return false;
  out.envelope.guide=route;
  out.reference_lateral=lateral;
  out.base.speed=out.command.speed=limit;
  out.track_envelope=limit;
  out.obstacle_exit=exit;
  return true;
}

// Seed a fit only from foreground returns in the live occupancy map. Work
// in the LiDAR frame until the silhouette and size have been measured.
// Missing or occluded faces keep raw occupancy and cannot shrink a track.
// update_boxes 함수는 KN_Yeon 담당 (Git 이력 기준)
bool update_boxes(SeenBoxes& boxes,const Memory& map,const Scan& scan,BeamView raw,float range_limit){
  const auto& car=scan.pose;
  boxes.erase(std::remove_if(boxes.begin(),boxes.end(),[&](const SeenBox& b){
    return scan.stamp-b.stamp>1.4;
  }),boxes.end());
  if(!raw.ranges || raw.count<beams)return false;
  bool acquired=false;
  const float cs=cosf(car.yaw),sn=sinf(car.yaw);
  const float sx=car.x+.27f*cs,sy=car.y+.27f*sn;
  int first=-1,last=-1;
  float prev_x=0,prev_y=0;
  auto finish=[&]{
    const int start=first;
    first=-1;
    if(start<0 || last<start)return;
    const int seed=int(std::lround(double((start+last)/2)*(raw.count-1)/(beams-1)));
    BoxFit fit=measure_box(raw,seed);
    // A single sparse beam can still cover a complete, well-resolved
    // face in the original scan. Reject isolated returns, not thin objects.
    if(!fit || (last==start && (fit.samples<7 || fit.rms>.032f)))return;
    const float x=sx+cs*fit.x-sn*fit.y,y=sy+sn*fit.x+cs*fit.y;
    fit.x=x;fit.y=y;fit.yaw=wrap(fit.yaw+car.yaw);
    if(!fits_free_space(map,fit))return;
    auto closest=boxes.end();float best=INFINITY;
    for(auto it=boxes.begin();it!=boxes.end();++it){
      const float dist=hypotf(it->x-x,it->y-y);
      if(dist<best && dist<.5f*(fit.size+it->size)+2*fit.pitch){best=dist;closest=it;}
    }
    if(closest==boxes.end()){
      fit.stamp=scan.stamp;
      boxes.push_back({fit});acquired=true;
      return;
    }
    auto& b=*closest;
    if(scan.stamp<=b.stamp)return;
    // Weight independent frames, not repeated fragments. The uncertainty
    // includes one beam pitch at the target range. Hold the known extent
    // when an abrupt contraction suggests a partly occluded return.
    const float noise=fit.pitch+fit.rms+b.pitch+b.rms;
    if(fit.size+3*noise<.75f*b.size)return;
    const float gain=box_center_gain(scan.stamp-b.stamp,fit.size,b.size);
    b.x+=gain*(x-b.x);b.y+=gain*(y-b.y);
    b.size+=gain*(fit.size-b.size);
    b.yaw+=gain*std::remainder(fit.yaw-b.yaw,.5f*pi);
    b.pitch=fit.pitch;b.rms=fit.rms;b.samples=fit.samples;b.stamp=scan.stamp;
  };
  for(int i=0;i<beams;++i){
    const float r=scan.ranges[i];
    if(!scan.valid[i] || r<.12f || r>range_limit || r>=scan.range_max-.02f){finish();continue;}
    const float theta=car.yaw+(scan.explicit_angles?scan.angles[i]:scan.angle_min+i*(scan.angle_max-scan.angle_min)/(beams-1));
    const float x=sx+r*cosf(theta),y=sy+r*sinf(theta);
    if(map.obstacle_at(x,y)<.5f){finish();continue;}
    if(first>=0 && hypotf(x-prev_x,y-prev_y)>.18f)finish();
    if(first<0)first=i;
    last=i;prev_x=x;prev_y=y;
  }
  finish();
  return acquired;
}

struct LocalPass {
  Control command{};
  float cost=INFINITY;
  float offset=0;
};
// local_pass 함수는 KN_Yeon 담당 (Git 이력 기준)
LocalPass local_pass(const Frame& frame,const Memory& memory,double stamp,float previous_offset,const SeenBoxes& boxes){
  constexpr int steps=24, split=12;
  constexpr float ds=.11f;
  struct Branch {
    State state;
    int station=0;
    float first=0, risk=0, visible=0, worst_curve=0, nearest_box=2.f;
    bool visible_open=true;
  };
  auto extend=[&](Branch& branch,float offset,int begin,int end){
    auto& car=branch.state;
    for(int i=begin;i<end;++i){
      while(branch.station+1<points){
        const auto& a=frame.ref[branch.station];
        const auto& b=frame.ref[branch.station+1];
        if((car.x-.5f*(a.x+b.x))*(b.x-a.x)+(car.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
        ++branch.station;
      }
      const auto& ref=frame.ref[std::min(points-1,branch.station+5)];
      const float d=.5f*(ref.hi+ref.lo)+offset*.5f*(ref.hi-ref.lo);
      const float dx=ref.x-d*sinf(ref.yaw)-car.x,dy=ref.y+d*cosf(ref.yaw)-car.y;
      const float target=clamp(atan2f(.6604f*(-sinf(car.yaw)*dx+cosf(car.yaw)*dy),
                                     fmaxf(.04f,dx*dx+dy*dy)),-.39f,.39f);
      if(i==0)branch.first=target;
      // Include one command interval at the measured steering angle.
      if(i>0){
        const float slew=3.f*ds/fmaxf(1.5f,frame.car.v);
        car.steer+=clamp(target-car.steer,-slew,slew);
      }
      const float curve=tanf(car.steer)/.3302f,turn=ds*curve;
      car.x+=ds*cosf(car.yaw+.5f*turn);car.y+=ds*sinf(car.yaw+.5f*turn);car.yaw=wrap(car.yaw+turn);
      if(footprint(memory,car,.075f)>.5f||gym_front_blocked(memory,car,.035f))return false;
      const float c=cosf(car.yaw),s=sinf(car.yaw);
      for(const auto& box:boxes){
        const float dx=box.x-car.x,dy=box.y-car.y;
        const float ex=fmaxf(0.f,fabsf(dx*c+dy*s)-.29f);
        const float ey=fmaxf(0.f,fabsf(dy*c-dx*s)-.102f);
        const float gap=hypotf(ex,ey)-.7071f*box.size;
        if(gap<.035f)return false;
        branch.nearest_box=fminf(branch.nearest_box,gap);
      }
      const float weight=1.f-.35f*i/steps;
      if(footprint(memory,car,.16f)>.5f)branch.risk+=2.f*weight;
      if(footprint(memory,car,.26f)>.5f)branch.risk+=.55f*weight;
      branch.risk+=.25f*target*target+.20f*d*d;
      if(i<split)branch.worst_curve=fmaxf(branch.worst_curve,fabsf(curve));
      if(branch.visible_open){
        const float c=cosf(car.yaw),s=sinf(car.yaw);
        for(float lateral:{-.10f,0.f,.10f}){
          if(!recently_free(memory,car.x+.29f*c-lateral*s,car.y+.29f*s+lateral*c,stamp)){
            branch.visible_open=false;break;
          }
        }
        if(branch.visible_open)branch.visible=(i+1)*ds;
      }
    }
    return true;
  };
  LocalPass best;
  for(float offset:{0.f,-.20f,.20f,-.40f,.40f,-.60f,.60f,-.85f,.85f}){
    Branch first{frame.car};
    if(!extend(first,offset,0,split))continue;
    for(float exit:{offset,0.f,-.50f,.50f}){
      Branch trial=first;
      if(!extend(trial,exit,split,steps))continue;
      const float speed=std::min({frame.cap,braking_cap(trial.visible,frame.brake),
                                  sqrtf(frame.lateral_accel/fmaxf(.01f,trial.worst_curve))});
      if(speed<.4f)continue;
      const float cost=trial.risk-.65f*trial.station+18.f*fmaxf(0.f,.26f-trial.nearest_box)+.9f*fabsf(offset-previous_offset)+.4f*fabsf(exit)+.6f*fabsf(exit-offset)
                      +.7f*fabsf(first.first-frame.car.steer)-.3f*speed;
      if(cost<best.cost)best={{first.first,speed},cost,offset};
    }
  }
  return best;
}

// Evaluate a held-wheel stop at each future cross section. The controller
// independently verifies the current command against the newest observation.
// bend_stop_clear 함수는 KN_Yeon 담당 (Git 이력 기준)
bool bend_stop_clear(const Memory& memory,const PathPoint& start,float speed,float brake){
  const float curve=start.kappa;
  const float length=.25f*speed+speed*speed/(2.f*brake)+.10f;
  const int steps=std::max(1,int(ceilf(length/.075f)));
  const float ds=length/steps;
  State car{start.x,start.y,start.yaw,speed,atanf(.3302f*curve)};
  for(int i=0;i<steps;++i){
    const float mid=car.yaw+.5f*ds*curve;
    car.x+=ds*cosf(mid);car.y+=ds*sinf(mid);car.yaw=wrap(car.yaw+ds*curve);
    if(footprint(memory,car,.095f)>.5f || gym_front_blocked(memory,car,.055f))return false;
  }
  return true;
}

// set_bend_braking_profile 함수는 KN_Yeon 담당 (Git 이력 기준)
bool set_bend_braking_profile(const Memory& memory,const Frame& frame,
                              std::array<PathPoint,97>& route,int done,float& min_speed){
  min_speed=1.65f;
  for(int j=done;j>=0;--j){
    auto& p=route[j];
    if(j<done && j%2){p.speed=route[j+1].speed;continue;}
    p.speed=0;
    for(float speed:{1.65f,1.35f,1.05f}){
      if(bend_stop_clear(memory,p,speed,frame.brake)){p.speed=speed;break;}
    }
    if(p.speed==0)return false;
    min_speed=fminf(min_speed,p.speed);
  }
  for(int j=done-1;j>=0;--j){
    const auto& q=route[j+1];auto& p=route[j];
    p.speed=fminf(p.speed,sqrtf(q.speed*q.speed+2.f*frame.brake*(q.s-p.s)));
  }
  // Account for travel before the first brake command takes effect.
  const int lag=std::min(done,int(ceilf(brake_delay*frame.car.v/.06f)));
  for(int j=0;j+lag<=done && lag>0;++j)route[j].speed=fminf(route[j].speed,route[j+lag].speed);
  return true;
}

// Replay the steering law and speed profile that will actually drive this
// path. A nominal centerline can miss the box while the delayed axle cuts it.
// bend_tracker_reaches 함수는 KN_Yeon 담당 (Git 이력 기준)
bool bend_tracker_reaches(const Path& path,int near,const State& car,float slip,Control previous,
                          const Memory& map,const SeenBoxes& boxes,float finish=INFINITY,bool require_steering_reserve=false,const BendGate* exit_gate=nullptr){
  if(near<0)return false;
  DynamicState dyn{{car.x,car.y,car.steer,car.v,car.yaw,car.yaw_rate,slip},{previous.steer,previous.steer}};
  float travel=0;int j=near;
  Control u=previous;
  for(int tick=0;tick<440;++tick){
    const State p=basic(dyn);
    while(j<points-1){
      const auto& a=path.p[j];const auto& b=path.p[j+1];
      if((p.x-.5f*(a.x+b.x))*(b.x-a.x)+(p.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
      ++j;
    }
    const auto& ref=path.p[j];
    if(!std::isfinite(p.x) || hypotf(p.x-ref.x,p.y-ref.y)>.21f)return false;
    if(tick==0 || travel>=.05f || j==points-1){
      travel=0;
      if(footprint(map,p,.09f)>.5f || gym_front_blocked(map,p,.065f))return false;
      PathPoint actual{};actual.x=p.x;actual.y=p.y;actual.yaw=p.yaw;actual.kappa=tanf(p.steer)/.3302f;
      for(const auto& box:boxes)
        if(pair_passage::box_gap(actual,{box.x,box.y,box.size})<.10f)return false;
      if(!bend_stop_clear(map,actual,p.v,6.f))return false;
    }
    if(j==points-1 || ref.s>=finish){
      return !exit_gate || (p.x-exit_gate->x)*cosf(exit_gate->yaw)+(p.y-exit_gate->y)*sinf(exit_gate->yaw)>.50f;
    }
    if(tick%3==0)u={passage_steer(path,j,p),fminf(ref.speed,path.p[std::min(points-1,j+2)].speed)};
    // Keep enough wheel angle to correct a small lateral tracking error
    // through the exit. Near a steering stop the nominal rollout alone is
    // insufficient evidence for increasing the approach speed.
    if(require_steering_reserve && fabsf(u.steer)>.34f)return false;
    dyn=physics_step(dyn,u,Vehicle{});travel+=.01f*p.v;
  }
  return false;
}

// Optimize speed on an already executable path. A broad gate can use
// some of the entry speed. Retain the terminal speed and each known
// braking restriction. Check the complete tracking maneuver again.
// tune_bend_entry 함수는 KN_Yeon 담당 (Git 이력 기준)
void tune_bend_entry(Path& path,const Frame& frame,const Memory& memory,
                     double stamp,const BendGates& gates,const SeenBoxes& boxes,float slip,Control previous,int near=0,const SeenBox* single=nullptr){
  const float demand=passage_steer(path,near,frame.car);
  if(fabsf(demand-frame.car.steer)>.11f || fabsf(demand)>.38f)return;
  Path faster=path;
  float local[points];
  for(int j=near;j<points;++j){
    const auto& p=path.p[j];
    local[j]=p.speed;

    const bool entry=single?((single->x-p.x)*cosf(p.yaw)+(single->y-p.y)*sinf(p.yaw)>=.5f*single->size+.30f):
                            bend_entry_room(gates,p.s);
    if(j==points-1 || p.speed<1.64f || !observed_front(memory,p.x,p.y,p.yaw,stamp))continue;
    float gap=INFINITY;
    for(const auto& box:boxes)gap=fminf(gap,pair_passage::box_gap(p,{box.x,box.y,box.size}));
    // An open section beyond a measured gate can recover speed while the
    // entire delayed rollout and its two lateral perturbations still fit.
    const bool open=gap>.225f && fabsf(atanf(.3302f*p.kappa))<.24f;
    const float upper=entry?(open?3.15f:2.95f):(open?2.65f:bend_passage_limit(p.kappa,gap));
    const float limit=fminf(frame.cap,upper);
    for(float trial:{3.15f,2.95f,2.65f,2.35f,2.10f,1.85f}){
      if(trial>limit || trial*trial*fabsf(p.kappa)>frame.lateral_accel)continue;
      if(bend_stop_clear(memory,p,trial,frame.brake)){local[j]=trial;break;}
    }
  }
  // At each downstream constraint reserve travel during actuator latency
  // before projecting the admissible speed backwards to the current axle.
  for(int j=near;j<points-1;++j){
    float limit=local[j];
    for(int k=j+1;k<points;++k){
      if(local[k]>=limit)continue;
      const float distance=faster.p[k].s-faster.p[j].s;
      const float available=fmaxf(0.f,distance-brake_delay*fmaxf(frame.car.v,limit));
      limit=fminf(limit,sqrtf(local[k]*local[k]+2.f*frame.brake*available));
    }
    faster.p[j].speed=fmaxf(path.p[j].speed,limit);
  }
  if(faster.p[near].speed<=path.p[near].speed+.01f)return;
  // Test a partial increase when the fastest candidate fails at an
  // uncertain entry. Every trial must pass all three delayed rollouts.
  const auto* exit=single || gates.empty()?nullptr:&gates.back();
  for(float share:{1.f,.55f}){
    Path trial=faster;
    if(share<1.f){
      if(faster.p[near].speed-path.p[near].speed<.25f)break;
      for(int j=near;j<points;++j)
        trial.p[j].speed=path.p[j].speed+share*(faster.p[j].speed-path.p[j].speed);
    }
    bool feasible=true;
    for(float side:{0.f,-1.f,1.f}){
      State start=frame.car;
      start.x-=side*.04f*sinf(start.yaw);
      start.y+=side*.04f*cosf(start.yaw);
      start.yaw=wrap(start.yaw+side*.035f);
      if(!bend_tracker_reaches(trial,near,start,slip,previous,memory,boxes,INFINITY,false,exit)){
        feasible=false;break;
      }
    }
    if(feasible){path=trial;return;}
  }
}

// Rebuild the speed profile from the conservative passage speeds on each
// scan. A new foreground gate in the planning horizon requires a new route.
// reusable_bend_speed 함수는 KN_Yeon 담당 (Git 이력 기준)
float reusable_bend_speed(const Path& path,int near,const BendGates& saved,const Frame& frame,
                          const Memory& map,double stamp,const SeenBoxes& boxes,
                          float slip,Control previous){
  if(saved.empty() || !path_valid(path,near,map,frame.car))return -1;
  const auto& ref=path.p[near];const auto& car=frame.car;
  if(hypotf(car.x-ref.x,car.y-ref.y)>=.11f || fabsf(wrap(car.yaw-ref.yaw))>=.19f)return -1;
  const float visible=visible_distance(path,near,map,stamp,true);
  if(visible<=stopping_distance(car.v,frame.brake))return -1;
  BendGates gates=saved;
  for(const auto& box:boxes){
    auto match=std::find_if(gates.begin(),gates.end(),[&](const BendGate& g){return hypotf(g.x-box.x,g.y-box.y)<.22f;});
    if(match!=gates.end()){match->x=box.x;match->y=box.y;match->size=box.size;continue;}
    if(stamp-box.stamp>.25)continue;
    for(int j=1;j<points && j*frame.spacing<=3.1f;++j){
      if(hypotf(frame.ref[j].x-box.x,frame.ref[j].y-box.y)<1.1f)return -1;
    }
  }
  if(!locate_bend_gates(path,gates))return -1;
  Path refreshed=path;
  for(auto& p:refreshed.p)p.speed=fminf(p.speed,1.65f);
  if(!bend_tracker_reaches(refreshed,near,car,slip,previous,map,boxes,INFINITY,false,&gates.back()))return -1;
  tune_bend_entry(refreshed,frame,map,stamp,gates,boxes,slip,previous,near);
  return std::min({refreshed.p[near].speed,refreshed.p[std::min(points-1,near+2)].speed,braking_cap(visible,frame.brake)});
}

// Retain the incumbent low-speed maneuver when a single-gate cache cannot
// be refreshed. Every increase above the passage speed needs a new certificate.
// cached_bend_speed 함수는 KN_Yeon 담당 (Git 이력 기준)
float cached_bend_speed(const Path& path,int near,const BendGates& gates,const Frame& frame,const Memory& map,
                        double stamp,const SeenBoxes& boxes,float slip,Control previous){
  if(near<0 || !path_valid(path,near,map,frame.car))return -1;
  const auto& ref=path.p[near];const auto& car=frame.car;
  const float visible=visible_distance(path,near,map,stamp,true);
  if(hypotf(car.x-ref.x,car.y-ref.y)>=.11f || fabsf(wrap(car.yaw-ref.yaw))>=.19f ||
     visible<=stopping_distance(car.v,frame.brake))return -1;
  const float fresh=reusable_bend_speed(path,near,gates,frame,map,stamp,boxes,slip,previous);
  if(fresh>=0 || gates.size()>1)return fresh;
  Path conservative=path;
  for(auto& p:conservative.p)p.speed=fminf(p.speed,1.65f);
  if(!bend_tracker_reaches(conservative,near,car,slip,previous,map,boxes))return -1;
  tune_bend_entry(conservative,frame,map,stamp,gates,boxes,slip,previous,near);
  return std::min({conservative.p[near].speed,conservative.p[std::min(points-1,near+2)].speed,
                   braking_cap(visible,frame.brake)});
}

// Preserve the motion planner's side choice. Only switch the speed and
// steering together after its measured multi-gate segment clears every test.
// verified_motion_group 함수는 KN_Yeon 담당 (Git 이력 기준)
float verified_motion_group(const Path& active,int near,const Frame& frame,const Memory& map,double stamp,
                            const SeenBoxes& boxes,float slip,Control previous,Control nominal,
                            Path& segment,BendGates& gates){
  if(near<0 || near>=points-3 || boxes.size()<2 || fabsf(nominal.speed-1.65f)>.001f)return -1;
  for(const auto& box:boxes){
    int j=0;float distance=INFINITY;
    for(int k=0;k<points;++k){
      float d=hypotf(frame.ref[k].x-box.x,frame.ref[k].y-box.y);
      if(d<distance){distance=d;j=k;}
    }
    if(distance>1.1f || j==0 || j*frame.spacing>5.4f)continue;
    const auto& ref=frame.ref[j];
    const auto crossing=pair_passage::crossing(active,box.x,box.y,ref.yaw);
    if(!crossing.end)return -1;
    if(crossing.end<=near)continue;
    gates.push_back({box.x,box.y,ref.yaw,active.p[crossing.end-1].s+
                    crossing.fraction*(active.p[crossing.end].s-active.p[crossing.end-1].s),box.size});
  }
  if(gates.size()<2)return -1;
  std::sort(gates.begin(),gates.end(),[](const auto& a,const auto& b){return a.station<b.station;});
  const auto& last=gates.back();int end=near+1;
  while(end<points && (active.p[end].s<last.station+.65f ||
        (active.p[end].x-last.x)*cosf(last.yaw)+(active.p[end].y-last.y)*sinf(last.yaw)<.65f))++end;
  if(end==points)return -1;
  segment=active;
  for(int k=0;k<points;++k){
    const float sample=near+float(k*(end-near))/(points-1);
    const int j=std::min(end-1,int(sample));const float t=sample-j;
    const auto& a=active.p[j];const auto& b=active.p[j+1];auto& p=segment.p[k];p=a;
    p.x+=t*(b.x-a.x);p.y+=t*(b.y-a.y);p.yaw=wrap(a.yaw+t*wrap(b.yaw-a.yaw));
    p.s+=t*(b.s-a.s);p.kappa+=t*(b.kappa-a.kappa);p.speed=std::min({1.65f,a.speed,b.speed});
  }
  if(!locate_bend_gates(segment,gates) || fabsf(passage_steer(segment,0,frame.car)-nominal.steer)>.06f)return -1;
  return reusable_bend_speed(segment,0,gates,frame,map,stamp,boxes,slip,previous);
}

// Plan a smooth bypass around the measured centres in track coordinates.
// Keeping a side choice through the next boxes avoids steering back onto
// the racing line in the middle of a chicane.
// joined_pass 함수는 KN_Yeon 담당 (Git 이력 기준)
LocalPass joined_pass(const Frame& frame,const Memory& memory,double stamp,
                      const SeenBoxes& boxes,float previous_offset,bool verify_bend=false,float slip=0,Path* verified_path=nullptr,Control previous_command={},BendGates* saved_gates=nullptr){
  struct Block {float along,lateral;const SeenBox* box;};
  std::vector<Block> blocks;
  for(const auto& box:boxes){
    int station=0;float best=INFINITY;
    for(int j=0;j<points;++j){
      const auto& r=frame.ref[j];
      const float dx=box.x-r.x,dy=box.y-r.y,d2=dx*dx+dy*dy;
      if(d2<best){best=d2;station=j;}
    }
    const auto& r=frame.ref[station];
    const float dx=box.x-r.x,dy=box.y-r.y;
    const float along=station*frame.spacing+dx*cosf(r.yaw)+dy*sinf(r.yaw);
    const float lateral=-dx*sinf(r.yaw)+dy*cosf(r.yaw);
    if(along<-.85f||along>5.4f||fabsf(lateral)>1.6f)continue;
    blocks.push_back({along,lateral,&box});
  }
  LocalPass best;
  if(blocks.empty())return best;
  std::sort(blocks.begin(),blocks.end(),[](const Block& a,const Block& b){return a.along<b.along;});
  if(verify_bend && blocks.size()>1){
    blocks.erase(std::remove_if(blocks.begin(),blocks.end(),[](const Block& b){return b.along<-.45f;}),blocks.end());
    if(blocks.size()<2 || blocks.size()>4)return best;
  }
  if(blocks.size()>4)blocks.resize(4);
  if(verify_bend && (blocks.front().along<.15f || blocks.front().along>3.1f ||
      stamp-blocks.front().box->stamp>.25 || !sharp_obstacle_turn(frame,blocks.front().along)))return best;
  const float ds=verify_bend?.06f:.12f;
  const int steps=verify_bend?96:36;
  BendGates gates;
  if(verify_bend){
    for(const auto& b:blocks){
      const int index=std::clamp(int(std::lround(b.along/frame.spacing)),0,points-1);
      gates.push_back({b.box->x,b.box->y,frame.ref[index].yaw,0,b.box->size});
    }
  }
  const bool group=verify_bend && blocks.size()>1;
  float exit_station=blocks.back().along+(group?.65f:.55f);
  if(verify_bend){
    // Follow the turn containing the gate through its first straight or
    // inflection; beyond this point a new bend can choose a different side.
    const int gate=std::clamp(int(blocks.back().along/frame.spacing),1,points-3);
    const float turn=wrap(frame.ref[gate+2].yaw-frame.ref[gate-1].yaw);
    int j=std::clamp(int(ceilf(exit_station/frame.spacing)),gate+1,points-2);
    for(;j<points-2;++j){
      const float ahead=wrap(frame.ref[j+2].yaw-frame.ref[j].yaw);
      if(ahead*turn<=0 || fabsf(ahead)<.35f*2*frame.spacing)break;
    }
    exit_station=j*frame.spacing;
  }
  const float speed=fmaxf(1.f,frame.car.v);
  const PassageDynamics dynamics(speed,verify_bend?ds:0.f);
  const float look=clamp(.45f+.065f*frame.car.v,.50f,.75f);
  // Vary the gate clearance as well as the side. A single lateral
  // target can exclude the only entry with an executable stop on the exit.
  constexpr float gaps[]={.66f,.49f,.83f,.98f};
  for(float gate_gap:gaps){
  if((!verify_bend || blocks.size()>1) && gate_gap!=gaps[0])break;
  for(unsigned mask=0;mask<(1u<<blocks.size());++mask){
    std::array<float,points> lane{};
    for(int j=0;j<points;++j){
      const auto& r=frame.ref[j];float lo=r.lo,hi=r.hi;
      for(size_t k=0;k<blocks.size();++k){
        const auto& b=blocks[k];const float delta=j*frame.spacing-b.along;
        // A rounded longitudinal transition leaves a plateau over the full box.
        const float q=clamp((fabsf(delta)-.35f)/1.65f,0.f,1.f);
        const float influence=1.f-q*q*(3.f-2.f*q);
        if(mask&(1u<<k))lo=fmaxf(lo,influence*fmaxf(0.f,b.lateral+gate_gap));
        else hi=fminf(hi,influence*fminf(0.f,b.lateral-gate_gap));
      }
      lane[j]=lo<=hi?clamp(0.f,lo,hi):clamp(.5f*(lo+hi),r.lo,r.hi);
    }
    // Compare an early turn with joining the lane directly. Each proposal
    // must carry the rear of the vehicle past the observed obstacle.
    const float entry_options[]={NAN,-.38f,-.19f,0.f,.19f,.38f};
    for(float entry:entry_options){
      std::array<PathPoint,97> trajectory{};
      if((!verify_bend || blocks.size()>1) && std::isfinite(entry))continue;
      State car=frame.car;float yaw_rate=car.yaw_rate,beta=slip;bool cleared=false;float cost=0,first=0,visible=0,min_gap=1.f,curve_cap=frame.cap;
      bool open=true;int station=0,done=0;
      auto record=[&](int j){
        auto& p=trajectory[j];p.x=car.x;p.y=car.y;p.yaw=car.yaw;p.s=j*ds;
        p.kappa=tanf(car.steer)/.3302f;p.speed=1.65f;
      };
      if(verify_bend)record(0);
      for(int i=0;i<steps;++i){
        while(station+1<points){
          const auto& a=frame.ref[station];const auto& b=frame.ref[station+1];
          if((car.x-.5f*(a.x+b.x))*(b.x-a.x)+(car.y-.5f*(a.y+b.y))*(b.y-a.y)<=0)break;
          ++station;
        }
        const int aim=std::min(points-1,station+int(look/frame.spacing+.5f));
        const auto& ref=frame.ref[aim];const float offset=lane[aim];
        const float dx=ref.x-offset*sinf(ref.yaw)-car.x,dy=ref.y+offset*cosf(ref.yaw)-car.y;
        const float target=verify_bend && std::isfinite(entry) && i*ds<.45f?entry:clamp(atan2f(.6604f*(-sinf(car.yaw)*dx+cosf(car.yaw)*dy),
                                        fmaxf(.025f,dx*dx+dy*dy)),-.395f,.395f);
        const float previous=car.steer;
        if(!i)first=target;
        else{
          const float slew=2.8f*ds/fmaxf(1.5f,frame.car.v);
          car.steer+=clamp(target-car.steer,-slew,slew);
        }
        const float kappa=tanf(car.steer)/.3302f,turn=ds*kappa;
        if(verify_bend){
          const auto next=dynamics.step(yaw_rate,beta,.5f*(previous+car.steer));
          const float direction=car.yaw+.5f*(next.turn+beta+next.slip);
          car.x+=ds*cosf(direction);car.y+=ds*sinf(direction);
          car.yaw=wrap(car.yaw+next.turn);yaw_rate=next.rate;beta=next.slip;
        }else{
          car.x+=ds*cosf(car.yaw+.5f*turn);car.y+=ds*sinf(car.yaw+.5f*turn);
          car.yaw=wrap(car.yaw+turn);
        }
        const float c=cosf(car.yaw),s=sinf(car.yaw);
        if(footprint(memory,car,.075f)>.5f||gym_front_blocked(memory,car,.035f))break;
        float gap=2.f;
        for(const auto& block:blocks){
          const float bx=block.box->x-car.x,by=block.box->y-car.y;
          const float ex=fmaxf(0.f,fabsf(c*bx+s*by)-.29f);
          const float ey=fmaxf(0.f,fabsf(c*by-s*bx)-.102f);
          gap=fminf(gap,hypotf(ex,ey)-.7071f*block.box->size);
        }
        if(gap<.045f)break;
        min_gap=fminf(min_gap,gap);
        if(footprint(memory,car,.16f)>.5f)cost+=.9f;
        cost+=.14f*offset*offset+2.5f*fmaxf(0.f,.25f-gap);
        const float curve=fmaxf(.01f,fabsf(kappa));
        curve_cap=fminf(curve_cap,sqrtf(frame.lateral_accel/curve+2.f*frame.brake*fmaxf(0.f,i*ds-.30f)));
        if(open){
          for(float lateral:{-.10f,0.f,.10f})
            if(!recently_free(memory,car.x+.29f*c-lateral*s,car.y+.29f*s+lateral*c,stamp)){open=false;break;}
          if(open)visible=(i+1)*ds;
        }
        ++done;
        if(verify_bend)record(done);
        if(verify_bend && station*frame.spacing>=exit_station){
          const auto& gate=gates.back();
          cleared=group?(car.x-gate.x)*cosf(gate.yaw)+(car.y-gate.y)*sinf(gate.yaw)>.60f:
                         (car.x-gate.x)*c+(car.y-gate.y)*s>.50f;
          if(cleared)break;
        }
      }
      if(verify_bend?!cleared:done*ds<1.45f)continue;
      float speed=std::min({frame.cap,braking_cap(visible,frame.brake),curve_cap,
                                  2.65f+2.5f*min_gap});
      if(speed<.5f)continue;
      const float offset=lane[std::min(points-1,int(1.f/frame.spacing))];
      cost+=4.f*(steps-done)-.30f*station+1.1f*fabsf(offset-previous_offset)-.3f*speed;
      if(verify_bend)
        cost=.1f*cost+12.f*fmaxf(0.f,.25f-min_gap)+.5f*fabsf(first-frame.car.steer)+.15f*done*ds;
      if(verify_bend && cost<best.cost){
        float min_speed=0;
        if(!set_bend_braking_profile(memory,frame,trajectory,done,min_speed))continue;
        cost+=2.f*(1.65f-min_speed);
        speed=fminf(speed,trajectory[0].speed);
      }
      if(cost<best.cost){
        if(verified_path){
          Path proposed{};proposed.candidate=bend_candidate;
          for(int k=0;k<points;++k){
            const float sample=float(k*done)/(points-1);
            const int n=std::min(done-1,int(sample));
            const float f=sample-n;
            const auto& u=trajectory[n];const auto& v=trajectory[n+1];
            auto& p=proposed.p[k];p=u;
            p.speed=fminf(u.speed,v.speed);p.s+=f*(v.s-u.s);p.x+=f*(v.x-u.x);p.y+=f*(v.y-u.y);
            p.yaw=wrap(u.yaw+f*wrap(v.yaw-u.yaw));p.kappa+=f*(v.kappa-u.kappa);
          }
          const bool located=locate_bend_gates(proposed,gates);
          if((group && !located) || !bend_tracker_reaches(proposed,0,frame.car,slip,previous_command,memory,boxes,
                                                         INFINITY,group,group?&gates.back():nullptr))continue;
          if(gates.size()>1){
            bool robust=true;
            for(float sign:{-1.f,1.f}){
              State perturbed=frame.car;
              perturbed.x-=sign*.04f*sinf(frame.car.yaw);perturbed.y+=sign*.04f*cosf(frame.car.yaw);
              perturbed.yaw=wrap(perturbed.yaw+sign*.035f);
              if(!bend_tracker_reaches(proposed,0,perturbed,slip,previous_command,memory,boxes,INFINITY,true,&gates.back())){robust=false;break;}
            }
            if(!robust)continue;
          }
          if(saved_gates)*saved_gates=located?gates:BendGates{};
          *verified_path=proposed;
        }
        best={{first,speed},cost,offset};
      }
    }
  }
  }
  if(verify_bend && verified_path && std::isfinite(best.cost)){
    const float original=verified_path->p[0].speed;
    if(group){
      locate_bend_gates(*verified_path,gates);
      tune_bend_entry(*verified_path,frame,memory,stamp,gates,boxes,slip,previous_command);
    }else tune_bend_entry(*verified_path,frame,memory,stamp,gates,boxes,slip,previous_command,0,blocks.front().box);
    if(verified_path->p[0].speed>original && best.command.speed>=original-.001f)
      best.command.speed=std::min({verified_path->p[0].speed,verified_path->p[2].speed,
                                   braking_cap(visible_distance(*verified_path,0,memory,stamp,true),frame.brake)});
  }
  return best;
}

struct Evidence {float x=0,y=0,width=0,length=0;bool valid=false;};
// hits 함수는 KN_Yeon 담당 (Git 이력 기준)
std::vector<std::array<float,2>> hits(const Memory& m,const Scan& scan){
  std::vector<std::array<float,2>> out;const auto& car=scan.pose;
  for(int b=0;b<beams;++b){
    if(scan.valid[b]<.5f||scan.ranges[b]>=scan.range_max-.02f)continue;
    float a=car.yaw+(scan.explicit_angles?scan.angles[b]:scan.angle_min+(scan.angle_max-scan.angle_min)*b/(beams-1));
    float x=car.x+.27f*cosf(car.yaw)+scan.ranges[b]*cosf(a),y=car.y+.27f*sinf(car.yaw)+scan.ranges[b]*sinf(a);
    if(m.obstacle_at(x,y)>.5f)out.push_back({x,y});
  }return out;
}
// Observe a compact foreground surface with a deeper beam on each side.
// Use a map clearance check to discard wall edges shifted by localization error.
// isolated_side_return 함수는 KN_Yeon 담당 (Git 이력 기준)
bool isolated_side_return(const Memory& memory,const Scan& scan,std::array<float,2>& center){
  const auto& car=scan.pose;
  const float cs=cosf(car.yaw),sn=sinf(car.yaw);
  float best=1.6f;
  bool found=false;
  for(int first=1;first+2<beams;++first){
    float range=scan.ranges[first];
    if(!scan.valid[first-1]||!scan.valid[first]||range<.18f||range>1.6f||
       scan.ranges[first-1]-range<.30f)continue;
    int last=first;
    while(last+1<beams && scan.valid[last+1] &&
          fabsf(scan.ranges[last+1]-range)<.28f &&
          fabsf(scan.ranges[last+1]-scan.ranges[last])<.12f)++last;
    if(last-first<2 || last+1>=beams || !scan.valid[last+1] ||
       scan.ranges[last+1]-scan.ranges[last]<.30f)continue;
    float lx=0,ly=0,ax=0,ay=0,bx=0,by=0;
    for(int j=first;j<=last;++j){
      float angle=scan.explicit_angles?scan.angles[j]:scan.angle_min+(scan.angle_max-scan.angle_min)*j/(beams-1);
      bx=.27f+scan.ranges[j]*cosf(angle);by=scan.ranges[j]*sinf(angle);
      if(j==first){ax=bx;ay=by;}
      lx+=bx;ly+=by;
    }
    const float width=hypotf(bx-ax,by-ay);
    lx/=last-first+1;ly/=last-first+1;
    if(width<.07f || width>.40f || lx<-.15f || lx>1.2f || fabsf(ly)>1.25f)continue;
    const float dist=hypotf(lx,ly);
    if(dist>=best)continue;
    const float x=car.x+cs*lx-sn*ly,y=car.y+sn*lx+cs*ly;
    if(!memory.base_free_disc(x,y,.25f))continue;
    best=dist;center={x,y};found=true;
  }
  return found;
}
// A square is first observed on its front face. Complete only the unknown
// cells directly behind adjacent non-wall returns, for the planning snapshot.
// complete_returns 함수는 KN_Yeon 담당 (Git 이력 기준)
void complete_returns(Request& req,const std::vector<std::array<float,2>>& hits,
                      const State& car,const SeenBoxes& boxes){
  const auto& m=req.map;
  const float sx=car.x+.27f*cosf(car.yaw),sy=car.y+.27f*sinf(car.yaw);
  for(size_t i=1;i<hits.size();++i){
    auto a=hits[i-1],b=hits[i];
    if(hypotf(a[0]-b[0],a[1]-b[1])>.14f)continue;
    // Only fill the shadow of a measured surface, using that track's depth.
    float side=0,best=INFINITY;
    for(const auto& box:boxes){
      const float d=hypotf(.5f*(a[0]+b[0])-box.x,.5f*(a[1]+b[1])-box.y);
      if(d<best && d<=.707107f*box.size+2*m.resolution){side=box.size;best=d;}
    }
    if(!(side>0))continue;
    for(float q:{0.f,.5f,1.f}){
      float x=a[0]+q*(b[0]-a[0]),y=a[1]+q*(b[1]-a[1]);
      const float dist=hypotf(x-sx,y-sy);
      if(dist<.15f)continue;
      float dx=(x-sx)/dist,dy=(y-sy)/dist;
      for(float t=.5f*m.resolution;t<side;t+=.5f*m.resolution){
        int col=int(floorf((x+t*dx-m.x0)/m.resolution)),row=int(floorf((y+t*dy-m.y0)/m.resolution));
        if(col<0||row<0||col>=m.width||row>=m.height)break;
        auto& cell=req.cells[row*m.width+col];
        if(cell==Free)break;
        if(cell==Unknown)cell=Occupied;
      }
    }
  }
}
// features 함수는 KN_Yeon 담당 (Git 이력 기준)
Features features(const Scan& scan,const Memory& m,const Path& p,int n,Control base,
                  const std::vector<std::array<float,2>>& observed){
  Features x{};const auto& car=scan.pose;
  for(int k=0;k<24;++k){
    float r=5;int count=0,begin=k*beams/24,end=(k+1)*beams/24;
    for(int i=begin;i<end;++i)if(scan.valid[i]>.5f){r=fminf(r,scan.ranges[i]);++count;}
    x[k]=clamp(r/5,0,1);x[k+24]=float(count)/std::max(1,end-begin);
  }
  const auto& q=p.p[n];float c=cosf(q.yaw),s=sinf(q.yaw);
  x[48]=car.v/3.5f;x[49]=car.steer/.4f;x[50]=car.yaw_rate/5;
  x[51]=base.steer/.4f;x[52]=base.speed/3.5f;
  x[53]=(-s*(car.x-q.x)+c*(car.y-q.y))/.5f;x[54]=wrap(car.yaw-q.yaw);x[55]=q.kappa/1.2f;
  Obstacle target{};target.x=q.x+1.5f*c;target.y=q.y+1.5f*s;target.size=0;
  if(p.hypothesis.count){
    target=p.hypothesis.boxes[0];for(int i=1;i<p.hypothesis.count;++i)
      if(hypotf(p.hypothesis.boxes[i].x-car.x,p.hypothesis.boxes[i].y-car.y)<hypotf(target.x-car.x,target.y-car.y))target=p.hypothesis.boxes[i];
  }else{
    float best=3.f;for(auto h:observed){
      float dx=h[0]-car.x,dy=h[1]-car.y,d=hypotf(dx,dy);
      if(d<best&&dx*cosf(car.yaw)+dy*sinf(car.yaw)>0){best=d;target.x=h[0];target.y=h[1];}
    }
  }
  // Historical neural checkpoint feature units, never a perception input.
  x[56]=target.size/.3f;
  float lo=INFINITY,hi=-INFINITY,left=INFINITY,right=-INFINITY;int count=0;
  for(auto h:observed){
    float dx=h[0]-target.x,dy=h[1]-target.y;if(hypotf(dx,dy)>.45f)continue;
    float a=c*dx+s*dy,b=-s*dx+c*dy;lo=fminf(lo,a);hi=fmaxf(hi,a);left=fminf(left,b);right=fmaxf(right,b);++count;
  }
  if(count>=2){x[57]=.5f*(lo+hi);x[58]=(left+right);x[59]=(right-left)/.5f;x[60]=(hi-lo)/.5f;x[61]=1;}
  for(int k=0;k<2;++k){
    const auto& look=p.p[std::min(points-1,n+6)];float d=0,sign=k?1.f:-1.f;
    for(float a=.04f;a<=.8f;a+=.04f){if(m.at(look.x-sign*a*sinf(look.yaw),look.y+sign*a*cosf(look.yaw))>.5f)break;d=a;}
    x[62+k]=d/.8f;
  }
  for(auto& a:x)a=std::isfinite(a)?clamp(a,-4,4):0;
  return x;
}
}
// Residual::Residual 함수는 KN_Yeon 담당 (Git 이력 기준)
Residual::Residual(const std::string& path){
  if(path.empty())return;
  std::ifstream f(path);std::string magic,extra;if(!(f>>magic)||(magic!="RCN1"&&magic!="RCN2"))throw std::runtime_error("RCN1 or RCN2 checkpoint required");
  load_values(f,w1_);load_values(f,b1_);load_values(f,w2_);load_values(f,b2_);load_values(f,w3_);load_values(f,b3_);
  if(magic=="RCN2"){load_values(f,gate_);load_values(f,gate_bias_);has_gate_=true;}
  if(f>>extra)throw std::runtime_error("unexpected RCN checkpoint data");
  enabled_=true;
}
// Residual::infer 함수는 KN_Yeon 담당 (Git 이력 기준)
Control Residual::infer(const Features& x,bool* defer)const{
  if(defer)*defer=false;
  if(!enabled_)return {};
  auto a=layer<48,feature_count>(x,w1_,b1_,true);auto b=layer<32,48>(a,w2_,b2_,true);
  if(defer&&has_gate_){
    float score=gate_bias_[0];
    for(size_t i=0;i<b.size();++i)score+=gate_[i]*b[i];
    *defer=score<0;
  }
  auto out=layer<2,32>(b,w3_,b3_,false);return {.08f*out[0],.5f*out[1]};
}
struct Driver::Impl {
  SeenBoxes boxes;
  Chicane chicane;
  BendGates bend_gates;Path bend_path{};double bend_created=-1;
  bool departure_ready=false;
  std::deque<std::pair<double,State>> recent_poses;
  Control previous_command{};
  float pass_offset=0;
  bool saved_no_path=false;
  double side_hit_stamp=-1,side_candidate_stamp=-1;
  std::array<float,2> side_candidate{};
  std::array<float,2> side_hit{};
  Track pace;std::vector<Width> pace_widths;
  Track track;std::vector<Width> original_widths;
  Settings cfg;std::vector<Width> widths;Residual net;PathResidual path_net;VisibilityAtlas atlas;
  std::mutex mutex;std::condition_variable cv;std::unique_ptr<Request> pending;
  std::shared_ptr<const Result> published;std::atomic<bool> stopping{false},failed{false};
  std::atomic<uint64_t> epoch{1};std::thread worker;
  std::atomic<ComputeLevel> compute_level{ComputeLevel::fixed};
  uint64_t generation=0,used_revision=0;
  double last_request=-1;Path active{};uint64_t active_generation=0;double active_stamp=0;
  bool defer_speculation=false;
  double feature_time=-1;
  Features last_features{};int last_near=-1;std::ofstream log;int log_tick=0;
  // Impl 함수는 KN_Yeon 담당 (Git 이력 기준)
  Impl(const Track& t,const Memory& m,Settings c):pace(pace_reference(t,m)),pace_widths(track_widths(pace,m)),track(c.hybrid_control && c.residual_checkpoint.empty()?bend_reference(t,m):t),original_widths(track_widths(t,m)),cfg(std::move(c)),widths(track_widths(track,m)),net(cfg.residual_checkpoint),path_net(cfg.path_checkpoint){
    if(net.enabled()&&path_net.enabled())throw std::invalid_argument("choose a control residual or a path residual");
    if(!(cfg.request_period>=.05f&&cfg.request_period<=.5f&&cfg.optional_budget_ms>=0&&cfg.optional_budget_ms<=250&&
      cfg.plan_age>=cfg.request_period&&cfg.plan_age<=2&&cfg.lateral_accel>0&&cfg.accel>0&&cfg.brake>0&&
      cfg.position_step>=.08f&&cfg.position_step<=.5f&&cfg.visibility_cost_weight>=0&&cfg.visibility_cost_weight<=2.f))
      throw std::invalid_argument("invalid scenario settings");
    if(!cfg.record_path.empty()){log.open(cfg.record_path);if(!log)throw std::runtime_error("cannot open scenario training log");}
    atlas=atlas_for(track,m,widths,cfg); // startup only; never scan or GT dependent
    worker=std::thread([this]{run();});
  }
  // ~Impl 함수는 KN_Yeon 담당 (Git 이력 기준)
  ~Impl(){stopping=true;cv.notify_all();if(worker.joinable())worker.join();}
  // run 함수는 KN_Yeon 담당 (Git 이력 기준)
  void run(){
    try{
      Optimizer opt;bool previous_measured=false;
      std::vector<Path> cache;uint64_t cache_epoch=0,revision=0;
      std::ofstream profile,capture,path_log;
      std::deque<std::pair<uint64_t,Frame>> sources;
      if(!cfg.gpu_profile.empty()){
        profile.open(cfg.gpu_profile);
        if(!profile)throw std::runtime_error("cannot open GPU profile");
        if(path_net.enabled()){
          path_log.open(cfg.gpu_profile+".path.csv");
          if(!path_log)throw std::runtime_error("cannot open path residual profile");
          path_log<<"monotonic_s,generation,inferences,changed_predictions,accepted,accepted_change,raw_checks,repair_checks,budget_expired,cache_size\n"<<std::fixed;
        }
        profile<<"monotonic_s,generation,optional,candidates,kernel_ms\n"<<std::fixed;
      }
      if(!cfg.gate_capture.empty()){
        capture.open(cfg.gate_capture);
        if(!capture)throw std::runtime_error("cannot open gate capture");
      }
      while(!stopping){
        std::unique_ptr<Request> req;
        {std::unique_lock<std::mutex> lock(mutex);cv.wait(lock,[&]{return stopping||pending!=nullptr;});if(stopping)return;req=std::move(pending);}
        auto begin=seconds();auto view=req->view();if(!path_net.enabled())opt.upload(view);
        if(req->measured_obstacle)build_observed_guide(req->frame,view);
        const bool new_obstacle=req->measured_obstacle&&(!previous_measured||cache_epoch!=req->epoch);
        previous_measured=req->measured_obstacle;
        if(cache_epoch!=req->epoch){cache.clear();sources.clear();cache_epoch=req->epoch;}
        cache.erase(std::remove_if(cache.begin(),cache.end(),[&](const Path& p){return begin-p.created>cfg.plan_age;}),cache.end());
        Result result;result.generation=req->generation;result.epoch=req->epoch;result.timestamp=req->timestamp;
        std::vector<VisibilityRank> jobs;
        if(cfg.visibility_enabled&&req->optional_budget_ms>0&&!atlas.entries.empty()){
          jobs=atlas.rank(req->frame,view);
          // Only a soft cost, and at most two spatially distinct watch targets.
          set_visibility_watches(req->frame,jobs,cfg.visibility_cost_weight);
          result.visibility_candidates=int(jobs.size());
          if(!jobs.empty()){
            result.first_visible_lead=jobs.front().lead;result.response_slack=jobs.front().slack;result.reveal_eta=jobs.front().eta;
          }
        }
        Path nominal{};
        auto save=[&](const std::vector<Path>& paths){
          for(auto p:paths)if(p.candidate>=0&&std::isfinite(p.cost)){
            p.created=req->timestamp;p.generation=req->generation;
            if(p.hypothesis.count==0)nominal=p;
            else{
              auto same=[&](const Path& old){
                if(old.hypothesis.count!=p.hypothesis.count)return false;
                for(int j=0;j<p.hypothesis.count;++j){
                  const auto x=old.hypothesis.boxes[j],y=p.hypothesis.boxes[j];
                  if(hypotf(x.x-y.x,x.y-y.y)>.12f||fabsf(x.size-y.size)>.01f)return false;
                }return true;
              };
              cache.erase(std::remove_if(cache.begin(),cache.end(),same),cache.end());
              cache.push_back(p);if(cache.size()>48)cache.erase(cache.begin());
            }
          }
          result.paths.clear();if(nominal.candidate>=0)result.paths.push_back(nominal);
          result.paths.insert(result.paths.end(),cache.begin(),cache.end());
          result.revision=++revision;
          result.compute_ms=float((seconds()-begin)*1000);
          auto ready=std::make_shared<const Result>(result);
          if(epoch.load()==req->epoch)std::atomic_store(&published,std::move(ready));
        };
        if(req->box_pass){
          if(cfg.hybrid_control && !net.enabled() && req->measured_blocks.size()>1)
            guide_short_pair(req->frame,req->measured_blocks,req->pass_preferences);
          if(cfg.hybrid_control && !net.enabled())
            guide_turn_exit(req->frame,req->measured_blocks,req->pass_preferences);
          PassageField passage(view,req->frame,req->pass_preferences);
          bool close_pair=false;
          if(cfg.hybrid_control && !net.enabled()){
            for(const auto& a:req->measured_blocks)for(const auto& b:req->measured_blocks)
              if(a.ahead>-.45f && a.ahead<3.f && b.ahead>a.ahead+.40f && b.ahead<a.ahead+2.f)close_pair=true;
          }
          const Path* prior=req->prior_near>=0?&req->prior_path:nullptr;
          // Publish a timely low-resolution route first in a chicane.
          // The delayed dynamics refinement can take several control ticks;
          // both versions face the same live join and stopping checks.
          if(cfg.hybrid_control && !net.enabled()){
            if(const auto* gate=outside_entry(req->frame,req->measured_blocks,req->pass_preferences)){
              auto route=plan_outside_entry(req->frame,view,passage,*gate);
              if(route.candidate>=0){
                route.refresh_station=first_pass_station(route,req->measured_blocks);
                save({route});
                continue;
              }
            }
          }
          const bool use_dynamics=close_pair;
          if(close_pair){
            auto provisional=search_motion(req->frame,view,&passage);
            if(provisional.candidate>=0)save({provisional});
          }
          auto motion=search_passage(req->frame,view,passage,prior,req->prior_near,use_dynamics);
          if(use_dynamics && (motion.candidate<0 || motion.passage_reserve<.075f)){
            for(float reserve:{.075f,.035f,0.f}){
              auto fine=search_clearance_class(req->frame,view,passage,reserve,prior,req->prior_near,true,true);
              if(fine.candidate>=0){motion=fine;break;}
            }
          }
          if(motion.candidate<0)motion=search_motion(req->frame,view,&passage);
          if(motion.candidate>=0 && !motion.tight_dynamic)
            motion=select_pair_passage(req->frame,view,passage,req->measured_blocks,motion);
          if(cfg.hybrid_control && !net.enabled())
            motion=select_bend_passage(req->frame,view,passage,req->measured_blocks,motion,close_pair,prior);
          if(motion.candidate>=0){
            if(motion.tight_dynamic)
              motion.refresh_station=first_pass_station(motion,req->measured_blocks);
            save({motion});
            continue;
          }
        }
        if(path_net.enabled()){
          int predictions=0,changes=0;
          bool accepted=false,accepted_change=false;
          std::array<double,48> checked_at{};
          int raw_checks=0,repair_checks=0;
          bool budget_expired=false;
          if(cfg.path_reuse_mode!="legacy"){
            std::vector<ReuseCandidate> candidates;
            if(req->returns.size()>=2){
              for(auto it=cache.rbegin();it!=cache.rend();++it){
                auto frame=std::find_if(sources.rbegin(),sources.rend(),[&](const auto& source){return source.first==it->generation;});
                if(frame!=sources.rend())candidates.push_back({&frame->second,&*it,int(it-cache.rbegin()),it->created+cfg.plan_age});
              }
            }
            // Reserve time for a full search on this asynchronous worker.
            const double deadline=std::min(begin+.004,req->timestamp+cfg.request_period);
            auto d=original_first(*req,candidates,path_net,cfg.path_reuse_mode=="geometry"?Repair::geometry:Repair::network,
                                  deadline,seconds);
            predictions=d.inferences;changes=d.changes;raw_checks=d.raw_checks;
            repair_checks=d.repair_checks;budget_expired=d.budget_expired;
            if(d.rank>=0 && epoch.load()==req->epoch){
              result.paths={d.path};result.revision=++revision;
              result.compute_ms=float((seconds()-begin)*1000);
              std::atomic_store(&published,std::make_shared<const Result>(result));
              accepted=true;accepted_change=d.repaired;
            }
          }else
          // Each cached cubic belongs to its generating frame. Use that frame,
          // even though the association and validation use the newest scan.
          for(auto it=cache.rbegin();it!=cache.rend()&&!accepted&&predictions<4;++it){
            if(req->returns.size()<2)break;
            auto frame=std::find_if(sources.rbegin(),sources.rend(),[&](const auto& s){return s.first==it->generation;});
            if(frame==sources.rend())continue;
            PathFeatures inputs;Hypothesis observed;std::array<int,2> sides{};
            if(!path_inputs(frame->second,*req,*it,inputs,observed,sides))continue;
            ++predictions;
            std::array<float,4> delta{};bool changed=false;
            if(!path_net.predict(inputs,delta,changed))continue;
            changes+=changed;
            if(!cfg.apply_path_delta)delta.fill(0);
            Path corrected;
            bool valid=validate_correction(frame->second,*req,*it,observed,sides,delta,corrected);
            const double decision=seconds();
            const auto rank=it-cache.rbegin();
            if(!cfg.path_capture_prefix.empty())checked_at.at(rank)=decision;
            if(!valid||decision-it->created>cfg.plan_age||epoch.load()!=req->epoch)continue;
            corrected.created=it->created;corrected.generation=req->generation;
            result.paths={corrected};result.revision=++revision;
            result.compute_ms=float((seconds()-begin)*1000);
            std::atomic_store(&published,std::make_shared<const Result>(result));
            accepted=true;accepted_change=changed&&cfg.apply_path_delta;
            if(changed&&!cfg.path_capture_prefix.empty())capture::save(cfg.path_capture_prefix,*req,cache,sources,
                int(rank),cfg.apply_path_delta,checked_at,decision,cfg.plan_age);
          }
          if(path_log.is_open())path_log<<req->timestamp<<','<<req->generation<<','<<predictions<<','
            <<changes<<','<<accepted<<','<<accepted_change<<','<<raw_checks<<','<<repair_checks<<','
            <<budget_expired<<','<<cache.size()<<'\n';
          if(accepted)continue;
          opt.upload(view);
          sources.emplace_back(req->generation,req->frame);
          if(sources.size()>16)sources.pop_front();
        }
        // Run the full observed search whenever there is no validated path.
        if(capture.is_open())capture<<nlohmann::json{{"t",req->timestamp},{"epoch",req->epoch},
          {"valid",req->gate_features_valid},{"obstacle",req->measured_obstacle},{"x",req->gate_features}}.dump()<<'\n';
        auto solve=[&](const Frame& frame,const std::vector<Hypothesis>& hypotheses,bool optional=false){
          float kernel_ms=0;
          const double started=seconds();
          auto paths=opt.solve(frame,hypotheses,profile.is_open()?&kernel_ms:nullptr);
          if(profile.is_open())profile<<started<<','<<req->generation<<','<<optional<<','
            <<hypotheses.size()*candidates<<','<<kernel_ms<<'\n';
          return paths;
        };
        auto actual=solve(req->frame,{Hypothesis{}});
        const bool primary_valid=actual.front().candidate>=0;
        if(actual.front().candidate<0){
          // In wide sections the nearest nonzero sample can be a metre away.
          // Keep the full horizon and resample around the racing line within a
          // vehicle length, using the identical map and dynamics checks.
          auto refined=req->frame;
          refined.lattice_radius=.58f;
          actual=solve(refined,{Hypothesis{}});
          if(actual.front().candidate<0 && refined.car.v<1.f){
            // At low speed, check the first vehicle length in quarter steps,
            // then regain the ordinary clearance before the horizon opens up.
            refined.recovery_sweep=true;
            actual=solve(refined,{Hypothesis{}});
          }
        }
        if(actual.front().candidate<0)actual.front()=search_motion(req->frame,view);
        if(actual.front().candidate<0){
          // Try a shorter fully checked path before declaring that no motion
          // is possible. The same speed profile must brake to zero at its end.
          auto shorter=frame_for(track,widths,req->frame.car,req->frame.cap,cfg,station_step*.5f);
          if(req->frame.have_guide){
            shorter.have_guide=true;
            for(int i=0;i<points;++i){
              int j=i/2;
              shorter.guide[i]=(i%2==0)?req->frame.guide[j]:.5f*(req->frame.guide[j]+req->frame.guide[j+1]);
            }
          }
          actual=solve(shorter,{Hypothesis{}});
          if(actual.front().candidate<0 && req->frame.car.v<.1f && !saved_no_path && !cfg.no_path_snapshot.empty()){
            // Optional worker-side capture of the exact stationary failure for offline replay.
            auto serialize_frame=[](const Frame& f){
              auto rows=nlohmann::json::array();
              for(const Row& r:f.ref)rows.push_back({r.x,r.y,r.yaw,r.lo,r.hi,r.wall_lo,r.wall_hi});
              return nlohmann::json{{"car",{f.car.x,f.car.y,f.car.yaw,f.car.v,f.car.steer,f.car.yaw_rate}},
                {"offset",f.offset},{"slope",f.slope},{"spacing",f.spacing},{"cap",f.cap},
                {"lateral_accel",f.lateral_accel},{"accel",f.accel},{"brake",f.brake},{"rows",rows}};
            };
            std::ofstream file(cfg.no_path_snapshot);
            file<<nlohmann::json{{"width",view.width},{"height",view.height},{"resolution",view.resolution},
              {"origin",{view.x0,view.y0}},{"cells",req->cells},{"full",serialize_frame(req->frame)},
              {"short",serialize_frame(shorter)}}.dump();
            saved_no_path=file.good();
          }
        }
        save(actual);
        if(req->optional_budget_ms<=0||(req->defer_speculation&&primary_valid&&!new_obstacle))continue;
        auto limits=[&](ComputeLevel level){
          return speculation_limits(level,begin,req->timestamp,req->request_period,req->optional_budget_ms,batch_size);
        };
        // Read live pressure between work units. Submitted GPU work runs to completion.
        auto adaptive_expired=[&]{
          const auto level=compute_level.load(std::memory_order_relaxed);
          return level!=ComputeLevel::fixed && seconds()>=limits(level).until;
        };
        if(adaptive_expired())continue;
        std::vector<Hypothesis> hypotheses(1);
        if(cfg.visibility_enabled&&!atlas.entries.empty()){
          // Refine only a bounded shortlist, on the worker, after the primary solve.
          for(size_t i=0;i<jobs.size();++i){
            const auto limit=limits(compute_level.load(std::memory_order_relaxed));
            if(i>=size_t(limit.refinements) || seconds()>=limit.until)break;
            if(epoch.load()!=req->epoch||stopping)break;
            {std::lock_guard<std::mutex> lock(mutex);if(pending)break;}
            refine_visibility(req->frame,view,jobs[i]);
          }
          if(adaptive_expired())continue;
          std::stable_sort(jobs.begin(),jobs.end(),[](const auto& a,const auto& b){return a.priority<b.priority;});
          append_pairs(jobs);
          std::stable_sort(jobs.begin(),jobs.end(),[](const auto& a,const auto& b){return a.priority<b.priority;});
          result.visibility_candidates=int(jobs.size());
          if(!jobs.empty()){
            result.first_visible_lead=jobs.front().lead;result.response_slack=jobs.front().slack;result.reveal_eta=jobs.front().eta;
          }
          // Don't repeatedly spend all of the optional budget on a recent,
          // still geometrically connectable hypothesis. Current-map validation
          // remains mandatory at selection, regardless of this scheduling hint.
          auto recent=[&](const Hypothesis& h){
            for(const auto& p:cache){
              if(begin-p.created>.18||p.hypothesis.count!=h.count||nearest_path(p,req->frame.car)<0)continue;
              bool same=true;
              for(int j=0;j<h.count;++j){
                const auto a=p.hypothesis.boxes[j],b=h.boxes[j];
                if(hypotf(a.x-b.x,a.y-b.y)>.10f||fabsf(a.size-b.size)>.01f){same=false;break;}
              }
              if(same)return true;
            }return false;
          };
          for(const auto& j:jobs)if(!recent(j.hypothesis))hypotheses.push_back(j.hypothesis);
          // Additional-size scenarios compete by urgency; no round-robin
          // rotation that could postpone a more urgent blind-corner target.
          set_visibility_watches(req->frame,jobs,cfg.visibility_cost_weight);
          save({}); // Publish refined diagnostics even when the budget is exhausted.
        }else{
          hypotheses=generate(req->frame,view,cfg);
          if(hypotheses.size()>5){
            auto first=hypotheses.begin()+5;
            std::rotate(first,first+(req->generation*batch_size)%(hypotheses.end()-first),hypotheses.end());
          }
        }
        for(size_t i=1;i<hypotheses.size()&&!stopping&&epoch.load()==req->epoch;){
          const auto limit=limits(compute_level.load(std::memory_order_relaxed));
          if(i-1>=size_t(limit.hypothesis_cap) || seconds()>=limit.until)break;
          {std::lock_guard<std::mutex> lock(mutex);if(pending)break;}
          size_t count=std::min<size_t>(limit.batch,hypotheses.size()-i);
          std::vector<Hypothesis> batch(hypotheses.begin()+i,hypotheses.begin()+i+count);
          auto solved=solve(req->frame,batch,true);
          if(cfg.visibility_enabled&&!atlas.entries.empty())result.visibility_completed+=int(count);
          save(solved);i+=count;
        }
      }
    }catch(const std::exception&){failed=true;}
  }
};
// Driver::Driver 함수는 KN_Yeon 담당 (Git 이력 기준)
Driver::Driver(const Track& t,const Memory& m,Settings c):impl_(new Impl(t,m,std::move(c))){}
Driver::~Driver()=default;
// Driver::set_compute_level 함수는 KN_Yeon 담당 (Git 이력 기준)
void Driver::set_compute_level(ComputeLevel level){
  impl_->compute_level.store(level,std::memory_order_relaxed);
}
// Driver::invalidate 함수는 KN_Yeon 담당 (Git 이력 기준)
void Driver::invalidate(){
  auto& a=*impl_;a.epoch.fetch_add(1);
  {std::lock_guard<std::mutex> lock(a.mutex);a.pending.reset();}
  std::atomic_store(&a.published,std::shared_ptr<const Result>{});
  a.chicane=Chicane{};a.recent_poses.clear();a.previous_command={};a.bend_path=Path{};a.bend_created=-1;a.departure_ready=false;a.boxes.clear();a.pass_offset=0;a.side_candidate_stamp=-1;a.side_hit_stamp=-1;a.active=Path{};a.active_stamp=0;a.last_request=-1;a.used_revision=0;a.last_near=-1;a.feature_time=-1;
}
// Driver::lidar_tracks 함수는 KN_Yeon 담당 (Git 이력 기준)
std::vector<BoxFit> Driver::lidar_tracks()const{
  return {impl_->boxes.begin(),impl_->boxes.end()};
}
// Driver::step 함수는 KN_Yeon 담당 (Git 이력 기준)
Action Driver::step(const Track& original,const Memory& m,const Scan& scan,float cap,BeamView raw){
  auto& a=*impl_;const auto& car=scan.pose;Action out;out.command=out.base={car.steer,0};const bool followed_path=a.last_near>=0;
  a.last_near=-1;
  if(a.failed){out.reason="scenario_gpu_error";return out;}
  double now=seconds();auto observed=hits(m,scan);
  // Keep a single nearby non-wall return only until the car clears it.
  bool approaching_obstacle=false;
  const float cs=cosf(car.yaw),sn=sinf(car.yaw);
  bool forward_obstacle=false;
  const bool tracker_only=a.cfg.hybrid_control && !a.net.enabled();
  out.envelope=tracker_envelope(car.v,cap,a.cfg.accel,a.cfg.brake,a.cfg.request_period,a.cfg.plan_age,scan.range_max);
  const auto& envelope=out.envelope;
  if(tracker_only)cap=envelope.command_cap;
  const float range_limit=tracker_only?fminf(scan.range_max,envelope.spacing*(points-1)):4.8f;
  const bool acquired_box=update_boxes(a.boxes,m,scan,raw,range_limit);
  if(tracker_only)
    out.envelope.command_cap=forward_clearance_cap(car,a.boxes,cap,a.cfg.brake,scan.stamp);
  // The outside approach is a setup line. Once an obstacle is measured in
  // a sharp turn, evaluate the bypass and exit in the original course frame:
  // the setup shift cannot redefine the obstacle station or the exit tangent.
  bool corner_gate=false;
  if(tracker_only && !a.boxes.empty()){
    const auto geometry=frame_for(original,a.original_widths,car,cap,a.cfg);
    for(const auto& box:a.boxes){
      int closest=0;float best=INFINITY;
      for(int j=0;j<points && j*geometry.spacing<4.2f;++j){
        const float distance=hypotf(box.x-geometry.ref[j].x,box.y-geometry.ref[j].y);
        if(distance<best){best=distance;closest=j;}
      }
      const float forward=(box.x-car.x)*cs+(box.y-car.y)*sn;
      if(best<1.1f && (closest>0 || forward>-.45f) &&
         sharp_obstacle_turn(geometry,closest*geometry.spacing)){corner_gate=true;break;}
    }
  }
  const auto& t=corner_gate?original:a.track;
  const auto& widths=corner_gate?a.original_widths:a.widths;
  const float plan_age=tracker_only?envelope.plan_age:a.cfg.plan_age;
  const float approach=tracker_only?envelope.approach:0.f;
  float approach_cap=cap;
  bool tight_pass=false,avoid_approach=false;
  for(const auto& hit:observed){
    const float x=hit[0]-car.x,y=hit[1]-car.y;
    const float along=cs*x+sn*y,across=fabsf(cs*y-sn*x);
    if(along>-.35f && along<fmaxf(3.f,approach) && across<1.2f){
      approaching_obstacle=true;
      // Reserve steering response before entering the clearance bottleneck.
      if(!m.base_free_disc(hit[0],hit[1],.13f) || across>.85f)continue;
      avoid_approach=true;
      tight_pass=tight_pass || !tracker_only || along<3.4f;
      const float entry_speed=passage_entry_speed;
      const float distance=fmaxf(0.f,along-1.f);
      approach_cap=fminf(approach_cap,tracker_only?approach_speed(along,envelope.speed,a.cfg.brake):sqrtf(entry_speed*entry_speed+2.f*a.cfg.brake*distance));
    }
    if(along>0 && along<fmaxf(3.5f,approach) && across<.85f)forward_obstacle=true;
  }
  std::array<float,2> center{};
  if(isolated_side_return(m,scan,center)){
    if(a.side_candidate_stamp>=0 && scan.stamp-a.side_candidate_stamp>0 &&
       scan.stamp-a.side_candidate_stamp<=.12 &&
       hypotf(center[0]-a.side_candidate[0],center[1]-a.side_candidate[1])<.18f){
      a.side_hit=center;a.side_hit_stamp=now;
    }
    a.side_candidate=center;a.side_candidate_stamp=scan.stamp;
  }
  if(a.side_hit_stamp>=0 && now-a.side_hit_stamp<1.25 && !forward_obstacle){
    const float behind=cs*(car.x-a.side_hit[0])+sn*(car.y-a.side_hit[1]);
    out.obstacle_exit=behind>.45f && behind<3.f;
  }
  // Estimate the velocity direction over roughly 100 ms even as the
  // sensor rate changes. A fixed number of frames is noisy at low speed.
  a.recent_poses.emplace_back(scan.stamp,car);
  while(a.recent_poses.size()>1 && (a.recent_poses.size()>20 ||
        (tracker_only?scan.stamp-a.recent_poses[1].first>=.095:a.recent_poses.size()>5)))
    a.recent_poses.pop_front();
  const State& old=a.recent_poses.front().second;
  const float dx=car.x-old.x,dy=car.y-old.y;
  const float slip=hypotf(dx,dy)>.16f?clamp(wrap(atan2f(dy,dx)-old.yaw-.5f*wrap(car.yaw-old.yaw)),-.32f,.32f):0.f;
  out.envelope.guide.slip=slip;
  // A shorter window detects yaw build-up during braking. Use only
  // estimates from the same scan trajectory and retain the long average
  // for low speed, where displacement is too small to estimate direction.
  float course_slip=slip, turn_rate=car.yaw_rate;
  if(tracker_only && car.v>3.5f){
    for(auto i=a.recent_poses.rbegin();i!=a.recent_poses.rend();++i){
      const double interval=scan.stamp-i->first;
      if(interval<.038)continue;
      const State& from=i->second;
      const float angle=wrap(car.yaw-from.yaw);
      const float dx=car.x-from.x,dy=car.y-from.y;
      const float distance=hypotf(dx,dy);
      if(distance>.12f && interval<.085){
        const float fast=wrap(atan2f(dy,dx)-from.yaw-.5f*angle);
        course_slip=slip+.65f*clamp(fast-slip,-.09f,.09f);
        turn_rate=clamp(angle*car.v/distance,car.yaw_rate-2.5f,car.yaw_rate+2.5f);
      }
      break;
    }
  }
  const float spacing=tracker_only && !tight_pass?envelope.spacing:station_step;
  auto frame=frame_for(t,widths,car,cap,a.cfg,spacing);
  // On a bend the next obstacle may already be in the corridor while it
  // is well outside a straight rectangle in the current vehicle frame.
  float provisional_bend_cap=cap,turn_limit=cap,entry_limit=cap;
  for(const auto& box:a.boxes){
    int nearest=0;float dist=INFINITY;
    for(int j=0;j<points && j*frame.spacing<fmaxf(3.4f,approach);++j){
      float d=hypotf(box.x-frame.ref[j].x,box.y-frame.ref[j].y);
      if(d<dist){dist=d;nearest=j;}
    }
    const float along=(box.x-car.x)*cs+(box.y-car.y)*sn;
    if(dist<1.35f && (nearest>0 || along>-.55f)){
      const float station=nearest*frame.spacing;
      if(tracker_only && scan.stamp-box.stamp<.42)
        out.envelope.command_cap=fminf(out.envelope.command_cap,
            curved_approach_cap(station,along,dist,box.size,car.v,a.cfg.brake,cap));
      avoid_approach=true;
      tight_pass=tight_pass || !tracker_only || station<(corner_gate && a.boxes.size()>1?4.1f:3.4f);
      approach_cap=fminf(approach_cap,tracker_only?approach_speed(station,envelope.speed,a.cfg.brake):
        sqrtf(passage_entry_speed*passage_entry_speed+2.f*a.cfg.brake*fmaxf(0.f,station-1.f)));
      if(tracker_only && (corner_gate || sharp_obstacle_turn(frame,station))){
        // Reserve one turning diameter and the command delay, then enter
        // at the speed used for the close-passage dynamics rollout.
        const float limit=bend_approach_limit(frame,nearest);
        turn_limit=fminf(turn_limit,limit);
        const auto bounds=bend_caps(frame,nearest,envelope.speed,limit);
        provisional_bend_cap=fminf(provisional_bend_cap,bounds.approach);
        entry_limit=fminf(entry_limit,bounds.entry);
      }
    }
  }
  float setup=0.f;
  const float turn_reserve=tracker_only?steering_reserve_cap(frame,&setup):cap;
  if(tracker_only){
    entry_limit=fminf(entry_limit,turn_reserve);
    out.envelope.command_cap=fminf(out.envelope.command_cap,turn_reserve);
  }
  const float observed_approach_cap=approach_cap;
  approach_cap=fminf(approach_cap,provisional_bend_cap);
  // Preserve close-passage resolution and the learned geometry in clutter.
  if(tight_pass && spacing>station_step)frame=frame_for(t,widths,car,cap,a.cfg);
  const float request_period=tracker_only?envelope.period:a.cfg.request_period;
  // A new face can change the reachable side before the next periodic
  // request. Refresh the measured gates on this scan in a tight bend.
  const bool evaluate_pair=tracker_only && a.cfg.same_side_pairs &&
                           (corner_gate || a.chicane.awaiting_exit(scan.stamp));
  if(a.last_request<0 || now-a.last_request>=request_period ||
     (acquired_box && tight_pass && evaluate_pair)){
    auto req=std::make_unique<Request>();req->frame=frame;req->frame.slip=slip;
    req->generation=++a.generation;req->epoch=a.epoch;req->timestamp=now;req->optional_budget_ms=a.cfg.optional_budget_ms;
    req->request_period=request_period;
    req->gate_features_valid=a.feature_time>=0&&now-a.feature_time<=.10;
    req->defer_speculation=req->gate_features_valid&&a.last_features[56]==0&&a.defer_speculation&&req->generation%4!=0;
    if(!a.cfg.gate_capture.empty())req->gate_features=a.last_features;
    req->frame.sensor.angle_min=scan.explicit_angles?scan.angles.front():scan.angle_min;
    req->frame.sensor.angle_max=scan.explicit_angles?scan.angles.back():scan.angle_max;
    req->frame.sensor.range=scan.range_max;
    const float snapshot_radius=fmaxf(8.5f,frame.spacing*(points-1)+.75f);
    m.scenario_snapshot(req->cells,req->map.width,req->map.height,req->map.resolution,req->map.x0,req->map.y0,car,scan.stamp,snapshot_radius);
    complete_returns(*req,observed,car,a.boxes);
    req->box_pass=tight_pass && !a.boxes.empty();
    if(req->box_pass){
      const int prior_near=nearest_path(a.active,car);
      if(prior_near>=0 && now-a.active_stamp<=plan_age && a.active.candidate>=0){
        req->prior_near=prior_near;req->prior_path=a.active;
      }
      for(const auto& box:a.boxes){
        const int j=t.closest({box.x,box.y,0});
        const auto& row=t.points[j];
        const float tx=cosf(row.yaw),ty=sinf(row.yaw);
        const float d=-(box.x-row.x)*ty+(box.y-row.y)*tx;
        if(tracker_only && a.cfg.same_side_pairs){
          const auto& last=t.points.back();const auto& start=t.points.front();
          const float length=last.s+hypotf(start.x-last.x,start.y-last.y);
          const float station=row.s+(box.x-row.x)*tx+(box.y-row.y)*ty;
          const float ahead=std::remainder(station-frame.station,length);
          if(ahead>=-3.f && ahead<frame.spacing*(points-1) && d>=widths[j].lo && d<=widths[j].hi)
            req->measured_blocks.push_back({{box.x,box.y,box.size},ahead,d,row.yaw,box.side,
                                            scan.stamp-box.stamp<=.20});
        }
        float left=widths[j].hi-d,right=d-widths[j].lo;
        // On the local cross-section, the difference in usable lane width
        // matters most when the narrow side leaves little tracking reserve.
        // The centre-to-wall distance includes half the obstacle. Once
        // both sides fit the box, swept vehicle and tracking reserve, extra
        // width alone does not justify crossing a clear racing line.
        const float needed=.71f*box.size+.13f+.32f+.09f;
        if(tracker_only){
          const auto room=passage_room(m,req->map,box.x,box.y,tx,ty,needed+.32f,left,right);
          left=room.hi;right=-room.lo;
        }
        const float squeeze=clamp((needed-fminf(left,right))/.24f,0.f,1.f);
        float bias=squeeze*clamp(8.f*(left-right),-6.f,6.f);
        const float free_line=fabsf(d)-.71f*box.size-.13f;
        if(free_line>0)
          bias-=(1.f-squeeze)*copysignf(clamp(10.f*free_line,0.f,2.5f),d);
        if(corner_gate && fabsf(d)<.32f){
          const int n=int(t.points.size());
          int end=j;
          for(int k=1;k<n;++k){
            end=(j+k)%n;
            if(hypotf(t.points[end].x-row.x,t.points[end].y-row.y)>1.4f)break;
          }
          bias+=setup_bias(wrap(t.points[end].yaw-row.yaw),left,right,needed);
        }
        if(box.side)bias+=.7f*box.side;
        if(bias)req->pass_preferences.push_back({box.x,box.y,tx,ty,bias});
      }
      if(evaluate_pair)
        a.chicane.observe(req->frame,req->measured_blocks,scan.stamp);
      // Reserve only the supported core. The measured surfaces and the
      // extrusion into unknown space above already constrain the boundary.
      // A circumscribed disk at a partial-face estimate closes real gaps.
      for(const auto& box:a.boxes){
        const float radius=.32f*box.size;
        const auto& grid=req->map;
        int cx=int((box.x-grid.x0)/grid.resolution),cy=int((box.y-grid.y0)/grid.resolution);
        const int n=int(ceilf(radius/grid.resolution));
        for(int y=std::max(0,cy-n);y<=std::min(grid.height-1,cy+n);++y)
          for(int x=std::max(0,cx-n);x<=std::min(grid.width-1,cx+n);++x){
            const float dx=grid.x0+(x+.5f)*grid.resolution-box.x;
            const float dy=grid.y0+(y+.5f)*grid.resolution-box.y;
            if(dx*dx+dy*dy<radius*radius)req->cells[y*grid.width+x]=Occupied;
          }
      }
    }
    if(a.path_net.enabled())req->returns=observed;
    for(int i=2;i<points && !req->measured_obstacle;i+=3){
      const auto& row=frame.ref[i];
      for(auto h:observed)if(hypotf(h[0]-row.x,h[1]-row.y)<.85f){req->measured_obstacle=true;break;}
    }
    {std::lock_guard<std::mutex> lock(a.mutex);a.pending=std::move(req);}
    a.cv.notify_one();a.last_request=now;
  }
  a.feature_time=-1;
  // RaceTLN is only eligible on its original racing line, not on a bypass.
  // Scan/local memory and the full vehicle envelope are checked along that line.
  const auto line=inspect_race_line(frame,m,scan.stamp,approach_cap,tracker_only?&envelope:nullptr);
  out.race_speed_cap=line.speed;
  bool race_clear=line.clear;
  // Allow the planner to set up the approach while the box is still outside
  // the immediate braking footprint of the racing line.
  const float obstacle_horizon=fmaxf(2.2f+.65f*car.v,approach);
  const int stride=tracker_only?1:2;
  for(int i=2;race_clear && i<points && i*frame.spacing<=obstacle_horizon;i+=stride){
    const auto& r=frame.ref[i];
    for(auto hit:observed){
      if(hypotf(hit[0]-r.x,hit[1]-r.y)<.43f){race_clear=false;break;}
    }
  }
  if(tracker_only){
    const int k=original.closest(car);
    const auto& raw=original.points[k];const auto& guided=t.points[k];
    if(hypotf(raw.x-guided.x,raw.y-guided.y)>.09f)race_clear=false;
  }
  out.race_clear=!corner_gate&&race_clear&&out.race_speed_cap>.05f;

  auto ready=std::atomic_load(&a.published);
  int near=nearest_path(a.active,car);
  bool active_ok=now-a.active_stamp<=plan_age&&path_valid(a.active,near,m,car);
  // Preserve a measured, dynamically reachable chicane instead of repeatedly
  // shifting its turning points. Validate against the latest occupancy and
  // measured pose every tick, including fresh free space for a complete stop.
  bool committed=false;
  // Only extend a maneuver the tracker was following on the previous
  // command. A local bypass can pass close to a stale path at another
  // heading; reacquiring it at full lock would unwind the wheel too soon.
  if(tracker_only && followed_path && tight_pass && a.active.tight_dynamic && near>=0 &&
     now-a.active_stamp<2.5 && a.active.p[near].s<a.active.refresh_station && path_valid(a.active,near,m,car)){
    const auto& ref=a.active.p[near];
    const float stopping=stopping_distance(car.v,a.cfg.brake);
    // A path selected on bend entry can put its axle close to the
    // obstacle by the time it reaches the crossing. Seek a fresh solution
    // while the vehicle can still brake and move laterally. Keep the
    // commitment for passages with enough clearance for tracking error.
    bool refresh_gate=false;
    if(a.active.candidate==bend_candidate){
      for(const auto& box:a.boxes){
        const auto& wp=t.points[t.closest({box.x,box.y,0})];
        const auto gate=pair_passage::crossing(a.active,box.x,box.y,wp.yaw);
        if(!gate.end || gate.end<=near)continue;
        const auto& sample=a.active.p[gate.end];
        const float ahead=sample.s-ref.s;
        if(ahead>stopping+tracker_lookahead(car.v,true)+.30f)continue;
        const float error=hypotf(ref.x-car.x,ref.y-car.y);
        if(pair_passage::box_gap(sample,{box.x,box.y,box.size})<.16f+error){
          refresh_gate=true;break;
        }
      }
    }
    committed=!refresh_gate && hypotf(ref.x-car.x,ref.y-car.y)<.17f && fabsf(wrap(ref.yaw-car.yaw))<.22f &&
      visible_distance(a.active,near,m,scan.stamp,true)>stopping &&
      a.active.p[points-1].s-ref.s>stopping+.40f;
    active_ok=active_ok||committed;
  }
  if(!committed && ready&&ready->epoch==a.epoch&&now-ready->timestamp<=plan_age){
    out.planner_ms=ready->compute_ms;out.hypotheses=int(ready->paths.size());
    out.visibility_candidates=ready->visibility_candidates;out.visibility_completed=ready->visibility_completed;
    out.first_visible_lead=ready->first_visible_lead;out.response_slack=ready->response_slack;out.reveal_eta=ready->reveal_eta;
    bool fresh=ready->revision!=a.used_revision;
    if(fresh||!active_ok){
      // Rank by observed evidence, not simulator positions; try a bounded number.
      std::vector<std::pair<float,int>> rank;rank.reserve(ready->paths.size());
      for(int i=0;i<int(ready->paths.size());++i){
        const auto& p=ready->paths[i];
        if(now-p.created>plan_age||nearest_path(p,car)<0)continue;
        float penalty=.3f*float(now-p.created);bool matches=true;
        for(int j=0;j<p.hypothesis.count;++j){
          auto h=p.hypothesis.boxes[j];float best=INFINITY;
          constexpr float hypothesis_tolerance=.04f;
          for(auto xy:observed)best=fminf(best,hypotf(xy[0]-h.x,xy[1]-h.y));
          if(best>.707107f*h.size+2*hypothesis_tolerance)matches=false;
          else penalty-=.10f;
        }
        // A hypothetical obstacle is not a confirmed reason to take a bypass.
        if(!matches)continue;
        rank.emplace_back(p.cost/std::max(1.f,p.p[points-1].s)+penalty,i);
      }
      std::sort(rank.begin(),rank.end());
      const bool check_join=a.cfg.verify_track_join && approaching_obstacle;
      const Path* chosen=nullptr;
      int chosen_near=-1,best_steps=-1,tried=0;
      float least_excess=INFINITY;
      bool considered=false;
      for(auto r:rank){
        if(tried++>=8)break;
        const auto& p=ready->paths[r.second];int n=nearest_path(p,car);
        if(!path_valid(p,n,m,car))continue;
        if(active_ok && !tight_pass && fabsf(wrap(p.p[n].yaw-a.active.p[near].yaw))>.20f)continue;
        const int clear=check_join?clear_join_steps(p,n,car,m):16;
        float excess=0;
        if(tracker_only && !tight_pass && p.candidate<candidates){
          const float steer=delayed_pursuit(p,n,car,approaching_obstacle,a.previous_command,slip);
          const auto feasible=reachable_tracking_command({steer,car.v},car.v,frame.lateral_accel);
          excess=fabsf(steer-feasible.steer);
        }
        if(clear>best_steps || (clear==best_steps && excess<least_excess)){
          chosen=&p;chosen_near=n;best_steps=clear;least_excess=excess;
          out.join_changed=considered;
        }
        considered=true;
        if(clear==16 && excess==0)break;
      }
      if(check_join && chosen && best_steps<16 && active_ok &&
         clear_join_steps(a.active,near,car,m)>best_steps){
        chosen=nullptr;out.join_changed=true;
      }
      if(chosen){
        a.active=*chosen;a.active_stamp=chosen->created;a.active_generation=chosen->generation;
        active_ok=true;near=chosen_near;
      }
      a.used_revision=ready->revision;
    }
  }
  // From rest, a one-scan fallback cannot sustain departure while the
  // asynchronous worker is still preparing the first reusable route.
  // A flying lap enters its new epoch already moving.
  if(tracker_only && !a.departure_ready){
    a.departure_ready=active_ok || car.v>.5f;
    if(!a.departure_ready){out.race_clear=false;out.reason="scenario_wait_departure";return out;}
  }
  if(avoid_approach)out.race_clear=false;
  const bool early_alignment=tracker_only && corner_gate && tight_pass && fast_bend_entry(frame);
  if(tracker_only && !a.boxes.empty()){
    if(a.cfg.same_side_pairs){
      const auto cross=a.chicane.follow(car,m,scan.stamp,slip,a.previous_command,observed_approach_cap);
      if(cross.speed>0){
        out.command=out.base=cross;
        out.track_envelope=out.tracking_cap=cross.speed;
        out.valid_plan=true;out.race_clear=false;out.reason="scenario_chicane";
        return out;
      }
    }
    // Before a correction replaces a recent bend path, retain its
    // clearance around the approaching faces still seen in the scan.
    std::vector<Obstacle> upcoming;
    if(early_alignment || (a.bend_created>=0 && now-a.bend_created<1.25)){
      for(const auto& box:a.boxes){
        const float ahead=(box.x-car.x)*cs+(box.y-car.y)*sn;
        if(ahead>.10f && ahead<2.4f && scan.stamp-box.stamp<=.25)
          upcoming.push_back({box.x,box.y,box.size});
      }
    }
    // A passing path that looks clear for a short distance cannot
    // release the turn limit before a full alignment rollout succeeds.
    if(early_alignment && !upcoming.empty())entry_limit=fminf(entry_limit,turn_limit);
    const Control turn=align_bend_exit(frame,m,scan.stamp,slip,a.previous_command,observed_approach_cap,upcoming);
    if(turn.speed>0){
      out.command=out.base=turn;
      out.track_envelope=out.tracking_cap=turn.speed;
      out.valid_plan=true;out.race_clear=false;out.reason="scenario_bend_alignment";
      return out;
    }
  }
  if(tracker_only && !corner_gate && !avoid_approach && !forward_obstacle){
    // Score the optimized line on the latest scan. The steering budget
    // is local to this tick, including guard alternatives.
    Frame open=frame_for(a.pace,a.pace_widths,car,turn_reserve,a.cfg,spacing);
    float verified=0;
    for(int j=1;j<points && j*open.spacing<=2.8f;++j){
      const auto& r=open.ref[j];State pose{r.x,r.y,r.yaw};
      if(footprint(m,pose,.23f)>.5f || gym_front_blocked(m,pose,.16f))break;
      const float nx=-sinf(r.yaw),ny=cosf(r.yaw);
      if(!recently_free(m,r.x+.20f*nx,r.y+.20f*ny,scan.stamp) ||
         !recently_free(m,r.x-.20f*nx,r.y-.20f*ny,scan.stamp))break;
      verified=j*open.spacing;
    }

    open.lateral_accel=1.67f*reference_lateral_request(open.lateral_accel,verified,open.offset,slip);
    open.car.yaw_rate=.63f*turn_rate+.37f*car.yaw_rate;
    if(reference_command(open,m,a.previous_command,course_slip,setup,scan.stamp,out)){
      out.reference_lateral=open.lateral_accel;
      return out;
    }
  }
  bool motion_path=active_ok && a.active.candidate>=candidates;
  // Keep a connected motion path on open turns. Re-solve a constrained
  // exit when the cross-section narrows or there is no usable path.
  const bool constrained_turn=turn_limit<2.50f || !motion_path || a.active.tight_dynamic;
  if(tracker_only && tight_pass && constrained_turn && car.v>.65f && car.v<3.2f){
    // Continue the verified maneuver while the axle follows its entry and
    // the current scan still clears the swept route and stopping distance.
    const int bend_near=nearest_path(a.bend_path,car);
    if(bend_near>=0 && now-a.bend_created<2.3){
      const float verified=cached_bend_speed(a.bend_path,bend_near,a.bend_gates,frame,m,scan.stamp,
                                             a.boxes,slip,a.previous_command);
      if(verified>=0){
        const float speed=fminf(observed_approach_cap,verified);
        out.command=out.base={passage_steer(a.bend_path,bend_near,car),speed};
        out.track_envelope=out.tracking_cap=speed;out.valid_plan=true;out.race_clear=false;
        out.reason=a.bend_gates.size()>1?"scenario_verified_group_track":"scenario_verified_bend_track";return out;
      }
    }
    a.bend_path=Path{};
    auto turn=joined_pass(frame,m,scan.stamp,a.boxes,a.pass_offset,true,slip,&a.bend_path,a.previous_command,&a.bend_gates);
    if(std::isfinite(turn.cost) && (a.bend_gates.size()<=1 || turn.command.speed>1.66f)){
      a.bend_created=now;
      // Publish the same first steering command used by the validation.
      turn.command.steer=passage_steer(a.bend_path,0,car);
      turn.command.speed=fminf(turn.command.speed,observed_approach_cap);
      a.pass_offset=turn.offset;
      out.command=out.base=turn.command;out.track_envelope=out.tracking_cap=turn.command.speed;
      out.valid_plan=true;out.race_clear=false;out.reason=a.bend_gates.size()>1?"scenario_verified_group":"scenario_verified_bend";
      return out;
    }
    a.bend_path=Path{};
  }
  // A worker result can arrive after the measured axle has passed its
  // starting pose. At a bend handoff, verify it from the current state
  // through the observed gate before it may replace the verified maneuver.
  bool rejected_handoff=false;
  if(corner_gate && motion_path && now-a.bend_created<1.25 && a.bend_created>=0){
    Path continuation=a.active;
    float finish=0;
    for(const auto& box:a.boxes){
      const auto& wp=t.points[t.closest({box.x,box.y,0})];
      const auto gate=pair_passage::crossing(continuation,box.x,box.y,wp.yaw);
      if(gate.end && continuation.p[gate.end].s+.55f>continuation.p[near].s)
        finish=fmaxf(finish,continuation.p[gate.end].s+.55f);
    }
    if(finish>0){
      for(auto& sample:continuation.p)sample.speed=fminf(sample.speed,1.65f);
      if(finish>continuation.p[points-1].s ||
         !bend_tracker_reaches(continuation,near,car,slip,a.previous_command,m,a.boxes,finish)){
        rejected_handoff=true;active_ok=false;motion_path=false;
      }
    }
  }
  if(tracker_only && a.departure_ready && car.v<.68f &&
     (!active_ok || (car.v<.14f && a.previous_command.speed<.25f))){
    const auto u=rejoin_bend(frame,m,scan.stamp,a.previous_command);
    if(u.speed>0){
      out.command=out.base=u;out.track_envelope=out.tracking_cap=u.speed;
      out.valid_plan=true;out.race_clear=false;out.reason="scenario_bend_rejoin";
      return out;
    }
  }
  if(!motion_path && (tight_pass || (!active_ok && approaching_obstacle))){
    LocalPass pass;
    if(rejected_handoff)
      pass=local_pass(frame,m,scan.stamp,a.pass_offset,a.boxes);
    bool joined=false;
    if(!std::isfinite(pass.cost)){
      pass=joined_pass(frame,m,scan.stamp,a.boxes,a.pass_offset);
      joined=std::isfinite(pass.cost);
    }
    if(!std::isfinite(pass.cost))pass=local_pass(frame,m,scan.stamp,a.pass_offset,a.boxes);
    if(std::isfinite(pass.cost)){
      a.pass_offset=pass.offset;
      if(tracker_only || !joined)pass.command.speed=fminf(pass.command.speed,approach_cap);
      out.command=out.base=pass.command;
      out.track_envelope=out.tracking_cap=pass.command.speed;
      out.valid_plan=true;out.race_clear=false;out.reason=joined?"scenario_joined_pass":"scenario_local_pass";
      return out;
    }
  }else a.pass_offset=0;
  if(!active_ok)return out;
  const auto& p=a.active;const auto& q=p.p[near];
  if(motion_path){
    for(auto& box:a.boxes){
      if(box.side)continue;
      const auto& ref=t.points[t.closest({box.x,box.y,0})];
      const float tx=cosf(ref.yaw),ty=sinf(ref.yaw);
      for(int j=near+1;j<points;++j){
        const auto& from=p.p[j-1];const auto& to=p.p[j];
        const float s0=(from.x-box.x)*tx+(from.y-box.y)*ty,s1=(to.x-box.x)*tx+(to.y-box.y)*ty;
        if(s0>0 || s1<0 || s1<=s0 || to.s-p.p[near].s>3.25f)continue;
        const float q=-s0/(s1-s0);
        const float lateral=(from.y+q*(to.y-from.y)-box.y)*tx-(from.x+q*(to.x-from.x)-box.x)*ty;
        if(fabsf(lateral)>.28f)box.side=lateral>0?1:-1;
        break;
      }
    }
  }
  float ey=-sinf(q.yaw)*(car.x-q.x)+cosf(q.yaw)*(car.y-q.y),heading=wrap(car.yaw-q.yaw);
  const bool narrow_motion=p.tight_dynamic || (motion_path && p.candidate>=candidates+1 && p.passage_reserve<.075f);
  const float steer=tracker_only && tight_pass && narrow_motion?passage_steer(p,near,car):
                    tracker_only && !tight_pass?delayed_pursuit(p,near,car,approaching_obstacle,a.previous_command,slip):
                                 pursuit_steer(p,near,car,approaching_obstacle,tracker_only);
  float visibility=visible_distance(p,near,m,scan.stamp,tracker_only);
  float profile=std::min(p.p[near].speed,p.p[std::min(points-1,near+2)].speed);
  if(tracker_only && avoid_approach && fabsf(ey)<.14f && fabsf(heading)<.18f)
    approach_cap=verified_passage_cap(p,near,m,visibility,approach_cap,profile,a.cfg.brake,scan.stamp);
  if(tracker_only && tight_pass){
    entry_limit=fminf(entry_limit,exit_alignment_cap(frame,envelope.speed));
    if(car.v>4.f)entry_limit=fminf(entry_limit,exit_braking_cap(frame));
  }
  if(tracker_only && !corner_gate && motion_path && !p.tight_dynamic &&
     p.passage_reserve>=.075f && fabsf(ey)<.085f && fabsf(heading)<.15f &&
     fabsf(steer)<.19f && fabsf(car.steer)<.22f && visibility>stopping_distance(3.75f,a.cfg.brake)){
    // The connected path has a full clearance class. Lift only the
    // generic approach limit. Local speed, visibility and both guard
    // rollouts remain hard bounds on acceleration.
    const float curvature=fmaxf(fabsf(steer),fabsf(car.steer));
    const float open=clamp((.20f-curvature)/.10f,0.f,1.f);
    const float pass_speed=3.75f+.50f*open;
    approach_cap=fmaxf(approach_cap,fminf(pass_speed,braking_cap(visibility,a.cfg.brake)));
  }
  float safe=std::min({entry_limit,approach_cap,profile,braking_cap(visibility,a.cfg.brake),
                       sqrtf(frame.lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(car.steer))))});
  if((p.candidate==candidates+1 || p.candidate==pair_candidate || p.candidate==bend_candidate) && tight_pass && p.passage_reserve<.075f)
    safe=fminf(safe,tracker_only && a.boxes.size()>1 ? 1.55f : 2.35f);
  if(p.tight_dynamic){
    float pace=p.passage_reserve>=.075f && visibility>1.3f?2.05f:1.65f;
    // When the entry is settled, check faster tracking all the way to
    // the next crossing with the actual wheel, slip and command delay.
    // Recheck the stopping arc at successive poses, including the nose.
    if(tracker_only && p.candidate!=bend_candidate && pace>2 && safe>pace &&
       fabsf(ey)<.10f && fabsf(heading)<.15f && fabsf(slip)<.14f && visibility>1.75f &&
       fabsf(steer)<.29f && p.p[points-1].s-q.s>2.f){
      const float finish=q.s+fminf(visibility,2.25f);
      float attempted=INFINITY;
      for(float limit:{2.85f,2.55f,2.30f}){
        const float trial=fminf(safe,limit);
        if(trial>=attempted || trial<=pace || visibility<stopping_distance(trial,a.cfg.brake)+.45f)continue;
        attempted=trial;
        Path probe=p;
        for(auto& sample:probe.p)sample.speed=fminf(sample.speed,trial);
        if(bend_tracker_reaches(probe,near,car,slip,a.previous_command,m,a.boxes,
                                finish,true)){
          pace=trial;break;
        }
      }
    }
    safe=fminf(safe,pace);
  }
  else if(corner_gate && tight_pass && !motion_path)safe=fminf(safe,turn_limit);
  if(tracker_only && tight_pass && motion_path && narrow_motion &&
     (!corner_gate || fabsf(wrap(frame.ref[std::min(points-1,int(1.45f/frame.spacing))].yaw-car.yaw))<.90f) &&
     car.v>.8f && car.v<3.6f && fabsf(ey)<.115f && fabsf(heading)<.21f &&
     fabsf(slip)<.18f && visibility>1.3f){
    // Keep the profile, sharp-exit, measured approach and actuator limits.
    // A previously unseen gate still has to fit in the current lidar map.
    const float bound=std::min({entry_limit,observed_approach_cap,profile,
                                braking_cap(visibility,a.cfg.brake),
                                race_steering_cap(car.steer,frame.lateral_accel),
                                race_steering_cap(steer,frame.lateral_accel)});
    float attempt=INFINITY;
    const bool settled=fabsf(ey)<.065f && fabsf(heading)<.10f && fabsf(slip)<.09f &&
                       fabsf(steer)<.24f && fabsf(car.steer)<.25f;
    const float cruise=p.passage_reserve>=.075f?(settled?3.65f:3.35f):(settled?2.85f:2.55f);
    for(float ceiling:{cruise,3.35f,2.95f,2.65f,2.35f,2.05f}){
      const float speed=fminf(bound,fminf(cruise,ceiling));
      if(speed<=safe+.03f || speed>=attempt)continue;
      attempt=speed;
      if(passage_preview(p,near,car,slip,a.previous_command,m,scan.stamp,visibility,
                         speed,a.cfg.brake,passage_steer)){
        safe=speed;
        break;
      }
    }
  }
  out.track_envelope=safe;
  out.tracking_cap=fmaxf(.3f,cap-3.f*fabsf(ey)-.8f*fabsf(heading));
  safe=fminf(safe,out.tracking_cap);
  out.base={clamp(steer,-.4f,.4f),fmaxf(0.f,safe)};
  a.last_near=near;
  a.feature_time=now;
  // In hybrid mode finish the geometric command before Race/Avoid selection.
  a.defer_speculation=false;
  Control delta{};
  if(!a.cfg.hybrid_control){
    a.last_features=features(scan,m,p,near,out.base,observed);
    delta=a.net.infer(a.last_features,&a.defer_speculation);
    out.residual_evaluated=a.net.enabled();
  }
  out.set_tracking_command(delta,frame.lateral_accel);
  if(tight_pass && motion_path && !p.tight_dynamic)
    out.command=track_with_clearance(m,car,p,near,out.command,slip,a.previous_command,tracker_only);
  if(tracker_only && p.tight_dynamic && car.v>1.f && car.v<2.8f &&
     fabsf(out.command.steer-car.steer)>.20f){
    // Re-check abrupt steering reversals in an already committed chicane
    // with the lateral dynamics and the next body-length clearance.
    const auto revised=track_with_clearance(m,car,p,near,out.command,slip,a.previous_command,true);
    if(fabsf(revised.steer-car.steer)<fabsf(out.command.steer-car.steer))out.command=revised;
  }
  if(a.cfg.hybrid_control){
    // Clearance search may change steering. Apply its corner speed cap to
    // the tracker arm as well, so a zero residual reproduces that arm.
    out.base=out.command;
    out.set_tracking_command({},frame.lateral_accel);
    if(tracker_only && !tight_pass && p.candidate<candidates)
      out.command=reachable_tracking_command(out.command,car.v,frame.lateral_accel);
    out.base=out.command;
    if(a.net.enabled() || a.log.is_open() || !a.cfg.gate_capture.empty())
      a.last_features=features(scan,m,p,near,out.base,observed);
  }
  if(tracker_only && motion_path && tight_pass && car.v>.65f && car.v<3.2f){
    Path segment;BendGates gates;
    const float verified=verified_motion_group(p,near,frame,m,scan.stamp,a.boxes,
                                              slip,a.previous_command,out.command,segment,gates);
    if(verified>1.66f && observed_approach_cap>1.66f){
      a.bend_path=segment;a.bend_gates=std::move(gates);a.bend_created=now;
      out.command=out.base={passage_steer(segment,0,car),fminf(verified,observed_approach_cap)};
      out.valid_plan=true;out.race_clear=false;out.track_envelope=out.tracking_cap=out.command.speed;
      out.chosen=p.candidate;out.generation=a.active_generation;out.reason="scenario_verified_motion_group";return out;
    }
  }
  if(tracker_only && fabsf(ey)<.16f && fabsf(heading)<.22f)
    recover_exit_speed(out,p,near,a.boxes,frame,m,visibility,slip,scan.stamp,
                       corner_gate && tight_pass?fminf(entry_limit,approach_cap+.48f):entry_limit);
  out.valid_plan=true;out.chosen=p.candidate;out.visible_m=visibility;out.age_ms=float((now-a.active_stamp)*1000);
  out.generation=a.active_generation;out.reason=p.candidate==bend_candidate?"scenario_bend_track":p.candidate==pair_candidate?"scenario_pair_track":motion_path?"scenario_motion_track":p.path_corrected?"scenario_path_residual":p.recovery_sweep?"scenario_swept_track":p.short_horizon?"scenario_short_track":(p.refined_lattice?"scenario_refined_track":"scenario_track");return out;
}
// Driver::correct_selected_avoid 함수는 KN_Yeon 담당 (Git 이력 기준)
void Driver::correct_selected_avoid(Action& action){
  auto& a=*impl_;
  // Local passes and planner waits have no matching path features.
  if(!a.cfg.hybrid_control || !a.net.enabled() || !action.valid_plan || a.last_near<0)return;
  action.set_tracking_command(a.net.infer(a.last_features,&a.defer_speculation),a.cfg.lateral_accel);
  action.residual_evaluated=true;
}
// Driver::applied 함수는 KN_Yeon 담당 (Git 이력 기준)
void Driver::applied(Control command){impl_->previous_command=command;}
// Driver::tracker_race_speed 함수는 KN_Yeon 담당 (Git 이력 기준)
float Driver::tracker_race_speed(const Action& action,Control race,float measured_speed)const{
  if(!action.valid_plan || action.visible_m<action.envelope.stop)return race.speed;
  // The proposed tracker speed already includes the vehicle speed ceiling.
  const auto& cfg=impl_->cfg;
  const float steer_cap=sqrtf(cfg.lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(race.steer))));
  const float supported=std::min({action.race_speed_cap,action.command.speed,action.track_envelope,steer_cap});
  const float v=action.envelope.speed;
  const float tolerance=fminf(.10f,atanf(cfg.lateral_accel*.3302f/fmaxf(.01f,v*v)));
  const float agreement=clamp(1.f-std::abs(race.steer-action.command.steer)/tolerance,0.f,1.f);
  const float increase=agreement*fmaxf(0.f,supported-race.speed);
  const float next_speed=std::max(race.speed,measured_speed)+cfg.accel*action.envelope.period;
  return fminf(race.speed+increase,next_speed);
}
// Driver::exit_race_speed 함수는 KN_Yeon 담당 (Git 이력 기준)
float Driver::exit_race_speed(const Action& path,Control race,float measured_speed) const{
  if(!path.valid_plan || !path.race_clear || !path.obstacle_exit ||
     fabsf(path.command.steer-race.steer)>.10f)return race.speed;
  const auto& cfg=impl_->cfg;
  const float steer_cap=sqrtf(cfg.lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(race.steer))));
  // Allow one planner interval of acceleration inside both validated speed envelopes.
  const float increment=cfg.accel*(cfg.hybrid_control && !impl_->net.enabled()?path.envelope.period:cfg.request_period);
  const float supported=std::min({path.command.speed,path.race_speed_cap,steer_cap,
                                  measured_speed+increment,race.speed+increment});
  return std::max(race.speed,supported);
}

// Driver::record 함수는 KN_Yeon 담당 (Git 이력 기준)
void Driver::record(const Memory& memory,const Scan& scan,const Action& action,const std::string& run){
  auto& a=*impl_;if(!a.log.is_open()||!action.valid_plan||a.last_near<0||a.log_tick++%8)return;
  const auto& car=scan.pose;const auto& p=a.active;const int n=a.last_near;
  Grid grid=memory.local(car,.08f);nlohmann::json ref=nlohmann::json::array();
  float c=cosf(car.yaw),s=sinf(car.yaw);
  for(int i=0;i<ref_n;++i){
    const auto& q=p.p[std::min(points-1,n+i)];float dx=q.x-car.x,dy=q.y-car.y;
    ref.push_back({c*dx+s*dy,-s*dx+c*dy,wrap(q.yaw-car.yaw),q.speed,q.s-p.p[n].s});
  }
  a.log<<nlohmann::json{{"run",run},{"features",a.last_features},{"base",{action.base.steer,action.base.speed}},
    {"state",{car.v,car.steer,car.yaw_rate}},{"grid",grid.cost},{"geometry",{grid.resolution,grid.x0,grid.y0}},
    {"ref",ref},{"stamp",scan.stamp}}.dump()<<'\n';
}
}
