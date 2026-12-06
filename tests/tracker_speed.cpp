#include "el/tracker_clearance.hpp"
#include "el/section_router.hpp"
#include <iostream>
#include <stdexcept>

using namespace el;
using namespace el::scenario;
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

int main(int argc,char** argv){
  check(argc==3,"expected Berlin and long-straight test maps");
  // Measured high-speed handoff on the Berlin noise panel. The speed
  // setpoint falls immediately, but the axle is still travelling at 6.21 m/s.
  const Control requested{.323f,3.015f};
  const auto handoff=reachable_tracking_command(requested,6.209f,9.2f);
  check(handoff.steer>0.f && handoff.steer<.080f && handoff.speed==requested.speed,
        "handoff must brake while the axle builds steering");
  check(reachable_tracking_command(requested,2.7f,9.2f).steer==requested.steer &&
        fabsf(reachable_tracking_command({-.323f,3.015f},6.209f,9.2f).steer+handoff.steer)<1.e-6f,
        "handoff releases steering with speed and treats both directions equally");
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
  const auto short_sensor=tracker_envelope(9,9,2.5f,3,.1f,.55f,10.f);
  check(short_sensor.spacing*(points-1)<=9.25f && short_sensor.command_cap<9.f &&
        short_sensor.stop>15.f,"short sensor range at measured overspeed");
  check(tracker_envelope(9,10,2.5f,3,.1f,.55f).command_cap==9.f,"tracker absolute ceiling");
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
  check(verified_passage_cap(straight,0,map,5.5f,3.25f,f.cap,f.brake,2.)>4.f,
        "room on a tracked passage should support acceleration above the entry speed");
  check(verified_passage_cap(straight,0,map,.6f,3.25f,f.cap,f.brake,2.)==3.25f,
        "short observed distance cannot raise the entry speed");
  auto guard=[&](){
    SectionRouter router;const auto e=envelope();
    return router.guard_external(map,f.car,{0,f.cap},f.cap,.025f,true,"cruise",Mode::Race,nullptr,false,{},2.,false,&e);
  };
  check(guard().command.speed==f.cap,"independent guard on open straight");
  f.car.v=2.f;
  const auto accelerating=guard().command;
  check(fabsf(drive_acceleration(f.car.v,accelerating.speed)-2.5f)<.001f,
        "open straight setpoint must request the configured Gym acceleration");
  f.car.v=f.cap-.1f;
  check(guard().command.speed==f.cap,"acceleration setpoint exceeds requested ceiling");
  f.car.v=f.cap;
  // A synthetic return on the centre beam is inside the measured braking trajectory.
  scan.stamp=2.;scan.ranges[beams/2]=1.25f;map.update(scan);
  check(verified_passage_cap(straight,0,map,5.5f,3.25f,f.cap,f.brake,2.)==3.25f,
        "foreground hit cannot unlock passage acceleration");
  check(!race().clear,"foreground hit on line retained Race");
  check(!stopping_arc_clear(map,f.car),"unsafe held-wheel stopping arc");
  check(guard().command.speed<f.cap,"guard accepted blocked stopping path");
  // A more distant return permits one verified preview interval of deceleration.
  map.reset();observe_straight(15.f);scan.ranges[beams/2]=3.60f;map.update(scan);
  f.car.v=4.f;
  const auto reduced=guard();
  const float first_reduction=envelope().speed-envelope().brake*envelope().preview;
  // A smaller speed cut on this same steering still clears the observed return.
  SectionRouter probe;
  const auto e=envelope();
  const auto feasible=probe.guard_external(map,f.car,{0,first_reduction+.12f},f.cap,.025f,
      true,"probe",Mode::Race,nullptr,false,{},2.,false,&e);
  check(fabsf(feasible.command.speed-first_reduction-.12f)<.001f,"fixture has a faster verified command");
  check(reduced.command.speed>=feasible.command.speed-.02f && reduced.command.steer==0 &&
        std::string(reduced.reason)=="scenario_guard_preview","excessive braking despite a verified intermediate speed");
  map.reset();
  check(guard().command.speed==0,"motion into an unobserved stopping corridor");
  // Run the same detection, plan materialization and final guard on a
  // synthetic straight long enough to observe the complete 9 m/s stop.
  map=Memory(argv[2]);f.car.x*=2;f.car.y*=2;
  f.car.v=f.cap=tracker_cruise_cap;f.spacing=envelope().spacing;
  check(tracker_lookahead(9.f,false)>tracker_lookahead(8.f,false),"speed-dependent straight pursuit");
  check(f.cap==9.f && fabsf(envelope().stop-15.42f)<.001f,"9 m/s stopping distance");
  for(int i=0;i<points;++i){f.ref[i].x=f.car.x+c*i*f.spacing;f.ref[i].y=f.car.y+s*i*f.spacing;}
  observe_straight(10.f);
  check(!race().clear && race().speed<f.cap && guard().command.speed<f.cap,"short sight at 9 m/s");
  observe_straight(18.f);
  check(race().clear && race().speed==9.f,"long observed race line");
  map.scenario_snapshot(snapshot.cells,snapshot.map.width,snapshot.map.height,snapshot.map.resolution,
                        snapshot.map.x0,snapshot.map.y0,f.car,2.,f.spacing*(points-1)+.75f);
  check(evaluate(f,snapshot.view(),{},0,straight)<invalid_cost && straight.p[2].speed==9.f,
        "long geometric path and terminal brake");
  check(guard().command.speed==9.f,"full observed stop beyond three seconds");
  scan.ranges[beams/2]=12.f;map.update(scan);
  check(!race().clear && guard().command.speed<9.f,"obstacle beyond old snapshot");
  std::cout<<"cruise "<<f.cap<<" m/s, stop "<<envelope().stop<<" m, horizon "<<f.spacing*(points-1)<<" m\n";
}
