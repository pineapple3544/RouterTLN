#include "el/tracker_clearance.hpp"
#include "el/section_router.hpp"
#include <iostream>
#include <stdexcept>

using namespace el;
using namespace el::scenario;
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

int main(int argc,char** argv){
  check(argc==2,"expected Berlin map");
  Frame f;f.cap=5.5f;f.brake=3.f;f.lateral_accel=5.5f;
  f.car={6.442304f,-8.163596f,-1.684935f,f.cap};
  auto envelope=[&](){return tracker_envelope(f.car.v,f.cap,2.5f,f.brake,.10f,.55f);};
  f.spacing=envelope().spacing;
  const float required=stopping_distance(f.cap,f.brake);
  check(fabsf(required-6.26167f)<.0001f && fabsf(braking_cap(required,f.brake)-f.cap)<1.e-5f,"stopping model");
  check(points*station_step-station_step<required && (points-1)*f.spacing>required,"extended cruise horizon");
  const auto below=tracker_envelope(4.6f,4.5999f,2.5f,3,.1f,.55f);
  const auto above=tracker_envelope(4.6f,4.6001f,2.5f,3,.1f,.55f);
  check(fabsf(below.stop-above.stop)<.001f && fabsf(below.preview-above.preview)<.001f,"old profile boundary");
  const auto slow=tracker_envelope(1,5.5f,2.5f,3,.1f,.55f);
  const auto lower_cap=tracker_envelope(5.5f,3,2.5f,3,.1f,.55f);
  check(slow.speed==1.25f && slow.preview<above.preview && slow.stop<below.stop && slow.plan_age>above.plan_age,"speed adaptation");
  check(lower_cap.stop==required && lower_cap.spacing==f.spacing,"lower cap must retain measured-speed braking reserve");
  check(tracker_envelope(8,8,2.5f,3,.1f,.55f).spacing*(points-1)<=7.75f,"bounded map horizon");
  check(fabsf(approach_speed(approach_distance(f.cap,f.brake),f.cap,f.brake)-f.cap)<.0001f &&
        approach_distance(f.cap,f.brake)>5.f,"early passage braking");
  check(race_steering_cap(0.f,5.5f)>f.cap && race_steering_cap(.15f,5.5f)<4.f,"Race steering envelope");
  check(approach_speed(1.f,f.cap,f.brake)==passage_entry_speed,"near-box speed");
  const float c=cosf(f.car.yaw),s=sinf(f.car.yaw);
  for(int i=0;i<points;++i)f.ref[i]={f.car.x+c*i*f.spacing,f.car.y+s*i*f.spacing,f.car.yaw,-1,1,-1.2f,1.2f};
  Memory map(argv[1]);
  auto race=[&](){const auto e=envelope();return inspect_race_line(f,map,2.,f.cap,&e);};
  check(!race().clear && race().speed==0,"unseen racing line");
  Scan scan;scan.pose=f.car;scan.valid.fill(1);
  auto observe_straight=[&](float range){
    scan.range_max=range;scan.ranges.fill(range);
    for(int i=0;i<=12;++i){
      scan.stamp=1.7+.025*i;scan.pose.x=f.car.x-.1f*c*(12-i);scan.pose.y=f.car.y-.1f*s*(12-i);
      // Small heading changes put real free-space rays between prior beams.
      scan.pose.yaw=f.car.yaw+.004f*(i-12);
      map.update(scan);
    }
  };
  observe_straight(5.f);
  check(!race().clear && race().speed<5.5f,"short observed corridor at cruise");
  observe_straight(15.f);
  const auto open=race();
  check(open.clear && open.speed==5.5f,"full cruise on an observed straight");
  Request snapshot;
  map.scenario_snapshot(snapshot.cells,snapshot.map.width,snapshot.map.height,snapshot.map.resolution,
                        snapshot.map.x0,snapshot.map.y0,f.car,2.);
  Path straight;
  check(evaluate(f,snapshot.view(),{},0,straight)<invalid_cost && straight.p[2].speed==f.cap,
        "geometric path cannot support cruise after terminal braking");
  check(stopping_arc_clear(map,f.car),"bounded high-speed braking horizon");
  auto guard=[&](){
    SectionRouter router;const auto e=envelope();
    return router.guard_external(map,f.car,{0,f.cap},f.cap,.025f,true,"cruise",Mode::Race,nullptr,false,{},2.,false,&e);
  };
  check(guard().command.speed==f.cap,"independent guard on open straight");
  f.car.v=2.f;
  check(guard().command.speed==envelope().speed,"reachable acceleration on open straight");
  f.car.v=f.cap;
  // A synthetic return on the centre beam is inside the measured braking trajectory.
  scan.stamp=2.;scan.ranges[beams/2]=1.25f;map.update(scan);
  check(!race().clear,"foreground hit on line retained Race");
  check(!stopping_arc_clear(map,f.car),"unsafe held-wheel stopping arc");
  check(guard().command.speed<f.cap,"guard accepted blocked stopping path");
  // A more distant return permits one verified preview interval of deceleration.
  map.reset();observe_straight(15.f);scan.ranges[beams/2]=3.34f;map.update(scan);
  f.car.v=4.f;
  const auto reduced=guard();
  const float first_reduction=envelope().speed-envelope().brake*envelope().preview;
  check(fabsf(reduced.command.speed-first_reduction)<.0001f && reduced.command.steer==0 &&
        std::string(reduced.reason)=="scenario_guard_preview","verified speed reduction on intended steering");
  map.reset();
  check(guard().command.speed==0,"motion into an unobserved stopping corridor");
  f.car.v=8;f.cap=8;f.spacing=envelope().spacing;
  for(int i=0;i<points;++i){f.ref[i].x=f.car.x+c*i*f.spacing;f.ref[i].y=f.car.y+s*i*f.spacing;}
  observe_straight(15.f);
  check(!race().clear && race().speed<8,"map horizon too short for measured speed");
  std::cout<<"cruise "<<open.speed<<" m/s, stopping distance "<<required
           <<" m, planning horizon "<<(points-1)*lower_cap.spacing<<" m\n";
}
