#pragma once
#include "el/tracker_speed.hpp"
#include "el/lidar_box.hpp"
#include "el/scenario_compute.hpp"
#include <array>
#include <string>
#include <fstream>
namespace el::scenario {
constexpr int feature_count=64;
using Features=std::array<float,feature_count>;
class Residual {
 public:
  explicit Residual(const std::string& checkpoint="");
  Control infer(const Features&, bool* defer=nullptr)const;
  // enabled 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool enabled()const{return enabled_;}
 private:
  bool enabled_=false, has_gate_=false;
  std::array<float,32> gate_{};
  std::array<float,1> gate_bias_{};
  std::array<float,48*feature_count> w1_{};std::array<float,48> b1_{};
  std::array<float,32*48> w2_{};std::array<float,32> b2_{};
  std::array<float,2*32> w3_{};std::array<float,2> b3_{};
};
struct Settings {
  float request_period=.10f,optional_budget_ms=55.f,plan_age=.55f;
  float lateral_accel=5.5f,accel=2.5f,brake=3.f;
  float position_step=.20f;
  bool assume_passable=false,visibility_enabled=true;
  float visibility_cost_weight=.12f;
  bool hybrid_control=false,same_side_pairs=true;
  bool apply_path_delta=true,verify_track_join=false;
  std::string path_reuse_mode="legacy";
  std::string path_capture_prefix;
  std::string residual_checkpoint,record_path,no_path_snapshot,gpu_profile,gate_capture,path_checkpoint;
};
struct Action {
  TrackerEnvelope envelope{};
  Control base{},correction{},command{};
  bool residual_evaluated=false;
  bool valid_plan=false,race_clear=false;int hypotheses=0,chosen=-1;
  bool obstacle_exit=false,join_changed=false;
  float race_speed_cap=0,track_envelope=0,tracking_cap=0;
  float reference_lateral=0;  // for the current verified reference or passage only
  float planner_ms=0,age_ms=-1,visible_m=0;
  uint64_t generation=0;
  int visibility_candidates=0,visibility_completed=0;
  float first_visible_lead=-1,response_slack=-1,reveal_eta=-1;
  const char* reason="scenario_wait";

  // set_tracking_command 함수는 KN_Yeon 담당 (Git 이력 기준)
  void set_tracking_command(Control delta,float lateral_accel){
    correction=delta;
    const float steer=clamp(base.steer+delta.steer,-.4f,.4f);
    const float steer_cap=sqrtf(lateral_accel*.3302f/fmaxf(.01f,fabsf(tanf(steer))));
    command={steer,clamp(base.speed+delta.speed,0.f,fminf(base.speed,steer_cap))};
  }
};
class Driver {
 public:
  Driver(const Track&,const Memory&,Settings);~Driver();
  Driver(const Driver&)=delete;Driver& operator=(const Driver&)=delete;
  void invalidate();
  void applied(Control command);
  void set_compute_level(ComputeLevel level);
  float tracker_race_speed(const Action&,Control race,float measured_speed)const;
  float exit_race_speed(const Action& path,Control race,float measured_speed) const;
  Action step(const Track&,const Memory&,const Scan&,float cap,BeamView raw={});
  std::vector<BoxFit> lidar_tracks()const;
  void correct_selected_avoid(Action&);
  // Only for data collection, after publication; not a scored timing run.
  void record(const Memory&,const Scan&,const Action&,const std::string& run);
 private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
}
