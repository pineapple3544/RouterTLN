#include "el/tracker_clearance.hpp"
#include "el/scan_filter.hpp"
#include "el/startup_scans.hpp"
#include "el/bend_reference.hpp"
#include "el/pace_reference.hpp"
#include "el/lidar_box.hpp"
#include "el/scenarios.hpp"
#include <filesystem>
#include "el/section_router.hpp"
#include <iostream>
#include <stdexcept>

using namespace el;
using namespace el::scenario;
// check 함수는 KN_Yeon 담당 (Git 이력 기준)
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  check(argc==3,"expected Berlin and long-straight test maps");
  {
    check(!due_on_scan(.01,5.,5.,-1) && !due_on_scan(.01,5.,4.98,5.),"duplicate and held scans");
    check(!due_on_scan(.01,5.,4.998,-1) && !due_on_scan(.002,5.,4.98,-1),"coalesce burst");
    check(due_on_scan(.010,5.,4.99,-1) && due_on_scan(.026,5.,5.,5.),"fresh scan and watchdog");
    StartupScans startup;
    for(int i=0;i<=25;++i)
      check(!startup.ready(1+i*.1,10+i*.1,.01),"never arm during the initial cold burst");
    for(int i=0;i<40;++i)
      check(!startup.ready(13+i*.1,22+i*.1,.01),"a cold bridge gap restarts warmup");
    check(startup.ready(17,26,.01),"continuous scans arm the controller");
    check(!startup.ready(17.1,26.1,.151),"reject stale source");
    for(int i=0;i<=45;++i)
      check(!startup.ready(18+i*.1,27+i*.035,.01),"queued stamps cannot satisfy both clocks");
    startup.reset();
    for(int i=0;i<=45;++i)
      check(!startup.ready(23+i*.035,32+i*.1,.01),"receipt interval also required");
    check(!startup.ready(42,36.5,.01),"repeated scan cannot arm the controller");
  }
  {
    const float full=box_center_gain(.025,.25f,.30f);
    const float half=box_center_gain(.0125,.25f,.30f);
    check(fabsf(full-.28f)<1e-5 && fabsf((1-half)*(1-half)-(1-full))<1e-5,
          "box estimate is stable across different scan intervals");
    check(box_center_gain(0,.25f,.30f)==0 && box_center_gain(.025,.06f,.30f)<full,
          "do not overweight repeated or partial faces");
    check(box_center_gain(.3,.25f,.30f)<.5f,"occlusion cannot cause a full centre jump");
  }
  std::array<float,5> rays={1.98f,2.01f,2.05f,1.99f,1.97f};
  check(fabsf(surface_range(rays,2,0,30)-2.f)<1.e-5f,"smooth surface noise");
  check(surface_range(rays,0,0,30)==rays[0],"first beam unchanged");
  rays[2]=.7f;
  check(surface_range(rays,2,0,30)==.7f,"preserve narrow foreground");
  rays[3]=NAN;
  check(std::isnan(surface_range(rays,3,0,30)),"preserve missing measurements");
  rays[2]=2.f;
  check(surface_range(rays,2,0,30)==2.f,"no interpolation across missing rays");
  check(setup_bias(1.1f,.9f,1.f,.75f)<0 && setup_bias(-1.1f,1.f,.9f,.75f)>0,
        "prefer the open outside on either turn direction");
  check(setup_bias(.35f,.9f,1.f,.75f)==0 && setup_bias(1.1f,.9f,.60f,.75f)==0,
        "no turn preference on a straight or into a narrow side");
  {
    const float a=11.8f,full=reference_lateral_request(a,2.8f,.05f,-.03f);
    check(full>a && full<=1.25f*a,"bounded open-reference steering request");
    check(reference_lateral_request(a,1.1f,0,0)==a &&
          reference_lateral_request(a,3.f,-.18f,0)==a &&
          reference_lateral_request(a,3.f,0,.12f)==a &&
          reference_lateral_request(a,NAN,0,0)==a,"no excess request without observation and alignment");
    check(reference_lateral_request(a,1.8f,.05f,-.03f)<full &&
          reference_lateral_request(a,3.f,-.05f,.03f)==full,"continuous and symmetric transition");
  }
  const float base=clearance_pace(.15f,.12f,false,false);
  check(base==clearance_pace(.15f,.12f,true,true) &&
        base==clearance_pace(.15f,-.4f,true,false),"no pace increase without steering and braking reserves");
  check(clearance_pace(.15f,.12f,true,false)>base &&
        clearance_pace(.15f,.12f,true,false)==clearance_pace(.15f,-.12f,true,false),
        "permit a shallow measured pass in either direction");
  check(clearance_pace(.10f,.12f,true,false)==clearance_pace(.10f,.12f,true,true),"retain close clearance bound");
  {
    Frame sector;sector.cap=7.5f;sector.car.v=5.f;sector.lateral_accel=11.8f;sector.brake=7.8f;
    check(exit_braking_cap(sector)==sector.cap,"a straight has no extra exit limit");
    for(int i=0;i<points;++i)sector.ref[i].yaw=wrap(3.f+.62f*i*sector.spacing);
    const float bound=exit_braking_cap(sector);
    check(bound<4.5f && bound>4.25f,"anticipate a bend across the angle wrap");
    for(auto& r:sector.ref)r.yaw=-r.yaw;
    check(fabsf(exit_braking_cap(sector)-bound)<.001f,"mirrored exit speed");
  }
  for(int sign:{-1,1}){
    Frame corner;
    corner.cap=7.5f;corner.spacing=.125f;corner.brake=7.f;
    corner.offset=.44f*sign;
    const int gate=5;
    for(int j=0;j<points;++j){
      auto& r=corner.ref[j];
      const float distance=(j-gate)*corner.spacing;
      r.yaw=wrap(sign*(2.85f+.72f*clamp(distance,0.f,2.f)));
      r.wall_hi=1.40f;r.wall_lo=distance>=1.9f?-.54f:-1.40f;
    }
    auto caps=[&](){return bend_caps(corner,gate,4.f,2.80f);};
    check(caps().entry<=2.8f && caps().entry>=2.5f,
          "brake before an inside pass that tightens beyond the first gate");
    check(bend_caps(corner,gate,4.f,2.1f).entry==2.1f,"preserve the narrower passage limit");
    corner.offset*=-1;
    check(caps().entry==corner.cap,"do not apply inside braking to an outside entry");
    corner.offset*=-1;
    for(auto& r:corner.ref)r.wall_lo=-1.40f;
    check(caps().entry==corner.cap,"a wide exit retains the verified pass speed");
    for(auto& r:corner.ref){r.yaw=2.85f;r.wall_lo=-.54f;}
    check(caps().entry==corner.cap,"no turning correction on a straight exit");
  }
  for(int sign:{-1,1}){
    Frame f;
    f.cap=7.5f;f.spacing=.125f;f.brake=7.8f;
    f.car={0,0,sign*1.18f,3.82f,-sign*.21f};
    f.offset=sign*.78f;
    for(int j=0;j<points;++j)
      f.ref[j].yaw=wrap(sign*(1.46f+.74f*clamp(j*f.spacing-.65f,0.f,2.f)));
    check(exit_alignment_cap(f,3.82f)<2.8f,"reserve steering reversal when the last gate falls behind");
    f.offset*=-1;
    check(exit_alignment_cap(f,3.82f)==f.cap,"outside line retains room");
    f.offset*=-1;
    f.car.steer=.32f*sign;
    check(exit_alignment_cap(f,3.82f)==f.cap,"no extra reversal when already turned");
    f.car.steer=-.21f*sign;
    for(auto& row:f.ref)row.yaw=1.46f*sign;
    check(exit_alignment_cap(f,3.82f)==f.cap,"do not slow a straight handoff");
  }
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
  {
    Track original((std::filesystem::path(argv[1]).parent_path()/"global_waypoints.json").string());
    orient_track(original,false);
    const Track optimized=pace_reference(original,map);
    const auto& line=optimized.points;
    const size_t n=original.points.size();
    check(line.size()==n,"optimized line preserves all unique samples");
    auto length=[](const Track& t){
      const auto& a=t.points.front();const auto& b=t.points.back();
      return b.s+hypotf(b.x-a.x,b.y-a.y);
    };
    check(length(optimized)<length(original),"shorten the path without editing the map");
    // Changing which sample is first must not change where the controller
    // turns or reserves room for passing. Compare at equal physical samples.
    Track shifted=original;
    const size_t shift=n/3;
    std::rotate(shifted.points.begin(),shifted.points.begin()+shift,shifted.points.end());
    orient_track(shifted,false);
    const auto rotated=pace_reference(shifted,map);
    for(size_t j=0;j<n;++j){
      const auto& a=line[j];const auto& b=line[(j+1)%n];
      const auto& c=rotated.points[(j+n-shift)%n];
      const float ds=hypotf(b.x-a.x,b.y-a.y);
      check(ds>0 && fabsf(wrap(b.yaw-a.yaw))/ds<tanf(.4f)/.3302f,
            "optimized line respects wheel lock including the wraparound");
      check(map.base_free_disc(a.x,a.y,.34f),"optimized line clears static walls");
      check(hypotf(c.x-a.x,c.y-a.y)<.002f,"optimization is invariant to a cyclic shift");
      check(a.map_s==original.points[j].map_s && (!j || a.s>line[j-1].s),
            "optimization preserves map coordinates and remeasures monotonically");
    }
    Frame bend{};
    bend.car.v=6.f;bend.cap=8.1f;bend.brake=8.35f;bend.spacing=.15f;
    check(steering_reserve_cap(bend)==bend.cap,"a straight keeps the configured speed ceiling");
    auto turn_cap=[&](int first,float rate,float zero){
      for(int i=0;i<points;++i)
        bend.ref[i].yaw=wrap(zero+rate*bend.spacing*std::clamp(i-first,0,6));
      return steering_reserve_cap(bend);
    };
    const float approaching=turn_cap(20,1.1f,0.f);
    const float entering=turn_cap(5,1.1f,0.f);
    check(entering<approaching && approaching<bend.cap && entering<=4.45f,
          "reserve steering authority approaching a blind bend");
    check(fabsf(entering-turn_cap(5,-1.1f,0.f))<1.e-4f &&
          fabsf(entering-turn_cap(5,1.1f,3.05f))<1.e-4f,
          "corner braking is independent of handedness and angle wrap");
    check(turn_cap(5,.24f,0.f)==bend.cap,"release speed on a gentle exit");
    float setup=-1.f;
    check(steering_reserve_cap(bend,&setup)==bend.cap && setup==0.f,
          "clear a previous steering correction when the bend recedes");
    turn_cap(16,1.1f,0.f);
    const float staged=steering_reserve_cap(bend,&setup);
    check(staged<=4.6f && staged>entering && setup>.95f && setup<=1.f,
          "settle yaw before braking for the immediate gate");
    turn_cap(16,-1.1f,3.05f);
    check(fabsf(steering_reserve_cap(bend,&setup)-staged)<1.e-4f && setup>.95f,
          "approach correction is symmetric and wraps around pi");
    bend.cap=2.f;
    check(turn_cap(5,1.1f,0.f)<=bend.cap,"steering reserve never raises an existing cap");
    bend.spacing=0.f;
    check(steering_reserve_cap(bend)==0.f,"reject invalid spacing");
    const State approach{0,0,0,7.1f};
    auto test_passage=[&](std::vector<BoxFit> boxes){
      return forward_clearance_cap(approach,boxes,8.1f,8.35f,1.);
    };
    BoxFit first{},second{};
    first.x=3.8f;first.y=.12f;first.size=.24f;first.stamp=1.;
    second=first;second.x+=1.f;second.y=-.34f;
    const float single=test_passage({first});
    const float pair=test_passage({first,second});
    check(pair<single && single<approach.v,"brake before two closely spaced faces");
    check(test_passage({second,first})==pair,"box ordering must not change the limit");
    first.x=.31f;first.y=.52f;
    check(test_passage({first})==8.1f,"release the longitudinal limit once safely abeam");
    check(test_passage({first,second})<8.1f,"keep the next obstacle limit on exit");
    first.x=2.8f;first.y=.67f;
    const float small=test_passage({first});
    first.size=.52f;
    check(test_passage({first})<small,"use the measured width when computing side clearance");
    first.stamp=.05;
    check(test_passage({first})==8.1f,"ignore stale faces in the approach cap");
    const float distant=curved_approach_cap(4.65f,4.2f,.29f,.32f,7.2f,8.35f,8.1f);
    const float approach_limit=curved_approach_cap(3.55f,3.2f,.29f,.32f,7.2f,8.35f,8.1f);
    check(approach_limit<distant && distant<8.1f,"brake for a box around a bend");
    check(curved_approach_cap(2.5f,.28f,.17f,.32f,4.5f,8.35f,8.1f)==8.1f,
          "release approach speed as the front clears a face");
    check(curved_approach_cap(1.9f,1.9f,1.3f,.32f,5.f,8.35f,8.1f)==8.1f,
          "an object outside the upcoming path does not set a speed target");
    check(curved_approach_cap(2.5f,2.4f,.28f,.36f,5.f,8.35f,2.15f)<=2.15f,
          "keep a slower pre-existing speed cap");
    const auto stopped=SectionRouter::final_brake(map,{},0.f,{});
    check(stopped.speed==0.f && stopped.steer==0.f,"a stationary shutdown stays at rest");
    State moving=f.car;moving.v=7.35f;moving.yaw_rate=1.5f;moving.steer=.12f;
    const auto brake=SectionRouter::final_brake(map,moving,-.08f,{.13f,7.25f});
    check(brake.speed==0.f && std::isfinite(brake.steer) && fabsf(brake.steer)<=.4f,
          "terminal steering optimization never adds throttle");
    BrakeGuide steering;
    State test{0.f,0.f,0.f,4.f,.11f};
    int j=0;
    check(steering.steering(test,j)==test.steer,"empty prefix retains steering");
    steering.count=12;
    for(int sign:{-1,1}){
      j=0;
      for(int i=0;i<points;++i)steering.xy[i]={.125f*i,(i<steering.count?.025f:-.25f)*sign*i};
      const float wheel=steering.steering(test,j);
      check(j<steering.count && sign*wheel>0.f && fabsf(wheel)<=.4f,
            "brake steering follows only the verified prefix");
    }
    j=steering.count;
    check(steering.steering(test,j)==test.steer,"end of guide retains the current wheel");
    const Track guide=bend_reference(original,map);
    check(guide.points.size()==original.points.size(),"bend reference preserves waypoint correspondence");
    const auto room=track_widths(guide,map);
    for(size_t j=0;j<guide.points.size();++j){
      const auto& a=guide.points[j];
      const auto& b=guide.points[(j+1)%guide.points.size()];
      const float ds=hypotf(b.x-a.x,b.y-a.y);
      check(ds>0 && fabsf(wrap(b.yaw-a.yaw))/ds<tanf(.4f)/.3302f,
            "a change of turn direction must stay inside the steering envelope");
      check(room[j].hi>.35f && -room[j].lo>.35f,"approach line retains wall clearance");
      if(j)check(a.s>guide.points[j-1].s,"strictly increasing guide station");
      check(a.map_s==original.points[j].map_s,"guide preserves map station");
    }
  }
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
  // A tight new path can demand full lock during hard braking. The
  // measured speed is still much higher than the new setpoint.
  for(float direction:{-1.f,1.f}){
    auto car=f.car;
    car.v=5.77f;
    const auto e=tracker_envelope(car.v,7.5f,9.3f,7.8f,.065f,.55f);
    SectionRouter router;
    const auto turn=router.guard_external(map,car,{direction*.40f,3.03f},7.5f,.025f,true,"brake",
        Mode::Avoid,nullptr,true,{false,false,11.8f},2.,false,&e);
    check(turn.command.speed<=3.03f && fabsf(turn.command.steer)<.17f,
          "guard alternatives must respect the speed still carried into a turn");
  }
  f.car.v=2.f;
  auto room=[&](float visibility,double stamp,float steering=0.f){
    return passage_preview(straight,0,f.car,0.f,{},map,stamp,visibility,3.1f,6.f,
        [steering](const Path&,int,const State&){return steering;});
  };
  check(room(5.f,2.),"a settled passage may accelerate under the delayed steering model");
  check(!room(.8f,2.),"insufficient distance to stop");
  check(!room(5.f,6.),"expired corridor cannot authorize a speed increase");
  check(!room(5.f,2.,.4f),"do not leave the route while accelerating");
  f.car.v=4.8f;
  check(!room(2.4f,2.),"braking distance must include the actual entry speed");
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
  f.car.v=2.f;
  check(!room(5.f,2.),"recheck the whole swept route against a new return");
  f.car.v=f.cap;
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
  // At large steering angles a quarter-speed command may not fit.
  // Require the same immediate, observed and extended stop clearances
  // before permitting a slower movement.
  {
    State pose=f.car;pose.v=.12f;pose.steer=.38f;
    const auto tight=tracker_envelope(pose.v,7.5f,9.3f,7.8f,.065f,.55f);
    auto attempt=[&](bool valid){
      SectionRouter router;
      return router.guard_external(map,pose,{.39f,1.55f},7.5f,.025f,valid,"narrow",
                                    Mode::Avoid,nullptr,true,{},2.,false,&tight);
    };
    check(attempt(true).command.speed==0,"must not creep into unobserved space");
    observe_straight(5.f);
    scan.ranges[beams/2]=.30f;map.update(scan);
    const auto slow=attempt(true);
    check(std::string(slow.reason)=="scenario_verified_low_speed" &&
          slow.command.speed>0 && slow.command.speed<=.2f,"verified slow entry missing");
    check(attempt(false).command.speed==0,"missing plan permits no slow motion");
    scan.ranges[beams/2]=.20f;map.update(scan);
    check(attempt(true).command.speed==0,"must not advance into a blocked footprint");
    map.reset();
  }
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
  {
    Frame bend=f;bend.car.v=1.4f;bend.spacing=.125f;
    check(!align_bend_exit(bend,map,2.,0,{},2.f).speed,"no steering correction on a straight");
    for(int sign:{-1,1}){
      for(int j=0;j<points;++j){
        auto& r=bend.ref[j];
        r.yaw=wrap(bend.car.yaw+sign*(.48f+.8f*fminf(j*bend.spacing,1.25f)));
        if(j){
          const auto& p=bend.ref[j-1];
          r.x=p.x+bend.spacing*cosf(p.yaw);r.y=p.y+bend.spacing*sinf(p.yaw);
        }
      }
      const auto turn=align_bend_exit(bend,map,2.,0,{},2.f);
      check(turn.steer*sign>0 && turn.speed>0 && turn.speed<=1.5f,
            "apply a bounded correction toward the exit on a clear bend");
      const auto brisk=align_bend_exit(bend,map,2.,0,{},2.8f);
      check(brisk.steer*sign>0 && brisk.speed>1.5f && brisk.speed<=2.8f,
            "avoid a fixed crawl when a faster full turn and stop fit");
      check(brisk.speed>2.35f,"use the clear arc on a long observed exit");
      // The grid may contain only the visible edge. A correction must
      // also leave room for the rest of the observed square.
      const Obstacle gate{bend.car.x+.82f*c-.15f*sign*s,bend.car.y+.82f*s+.15f*sign*c,.30f};
      check(!align_bend_exit(bend,map,2.,0,{},2.8f,{gate}).speed,
            "a steering correction cannot cut through an observed gate");
      const Obstacle far{bend.car.x+3.f*c,bend.car.y+3.f*s,.30f};
      check(align_bend_exit(bend,map,2.,0,{},2.8f,{far}).speed==brisk.speed,
            "a distant box leaves the current turn intact");
      auto fast=bend;
      fast.car.v=3.75f;
      fast.offset=.40f*sign;
      for(auto& r:fast.ref){
        r.x+=fast.offset*sinf(fast.ref[0].yaw);
        r.y-=fast.offset*cosf(fast.ref[0].yaw);
      }
      check(!align_bend_exit(fast,map,2.,0,{},2.8f).speed,"no early intervention without a measured gate");
      const auto align=align_bend_exit(fast,map,2.,0,{},2.8f,{far});
      check(align.steer*sign>0 && align.speed>0 && align.speed<=2.8f,
            "start braking and aligning early when heading diverges at speed");
      check(!align_bend_exit(fast,map,2.,0,{},2.8f,{gate}).speed,"a fast approach must clear the entire gate");
      check(!align_bend_exit(fast,map,6.,0,{},2.8f,{far}).speed,"a fast approach requires live stopping room");
      check(!align_bend_exit(bend,map,6.,0,{},2.8f).speed,"never accelerate toward an unseen bend");
      check(!align_bend_exit(bend,map,6.,0,{},2.f).speed,"require current free-space observations");
      check(!align_bend_exit(bend,map,2.,0,{},.1f).speed,"low speed cap blocks correction");
      auto early=bend;
      for(int j=0;j<points;++j){
        auto& r=early.ref[j];
        r.yaw=wrap(r.yaw-sign*.21f);
        if(j){
          const auto& p=early.ref[j-1];
          r.x=p.x+early.spacing*cosf(p.yaw);r.y=p.y+early.spacing*sinf(p.yaw);
        }
      }
      early.offset=0;
      check(!align_bend_exit(early,map,2.,0,{},2.f).speed,"a small heading error on line can wait");
      early.offset=.32f*sign;
      for(auto& r:early.ref){
        r.x+=early.offset*sinf(early.ref[0].yaw);
        r.y-=early.offset*cosf(early.ref[0].yaw);
      }
      check(align_bend_exit(early,map,2.,0,{},2.f).speed>0,"reserve room to turn from an inside line");
      check(!align_bend_exit(early,map,6.,0,{},2.f).speed,"an early turn also needs live returns");
    }
  }
  map.scenario_snapshot(snapshot.cells,snapshot.map.width,snapshot.map.height,snapshot.map.resolution,
                        snapshot.map.x0,snapshot.map.y0,f.car,2.,f.spacing*(points-1)+.75f);
  check(evaluate(f,snapshot.view(),{},0,straight)<invalid_cost && straight.p[2].speed==9.f,
        "long geometric path and terminal brake");
  check(guard().command.speed==9.f,"full observed stop beyond three seconds");
  scan.ranges[beams/2]=12.f;map.update(scan);
  check(!race().clear && guard().command.speed<9.f,"obstacle beyond old snapshot");
  std::cout<<"cruise "<<f.cap<<" m/s, stop "<<envelope().stop<<" m, horizon "<<f.spacing*(points-1)<<" m\n";
}
