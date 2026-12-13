#include "el/map_paths.hpp"
#include "el/core.hpp"
#include "el/section_router.hpp"
#include "el/policy.hpp"
#include "el/scenarios.hpp"
#include "el/lap_epoch.hpp"
#include "el/scenario_driver.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include "el/scan_localizer.hpp"
#include "el/scan_filter.hpp"
#include "el/startup_scans.hpp"

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <atomic>
#include <thread>
#include <mutex>
#include <chrono>
#include <fstream>
#include <algorithm>
#include <csignal>
using namespace el;
// steady 함수는 KN_Yeon 담당 (Git 이력 기준)
static double steady(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class Controller:public rclcpp::Node {
 public:
  // Controller 함수는 KN_Yeon 담당 (Git 이력 기준)
  Controller():Node("el_native_controller"){
    auto root=declare_parameter<std::string>("map_dir",el::default_map_dir);
    track_=std::make_unique<Track>(root+"/global_waypoints.json");memory_=std::make_unique<Memory>(el::map_stem(root)+".yaml");
    const auto& start=track_->points.front();
    finish_={start.x,start.y,start.yaw,track_->start_left,track_->start_right,track_->points.back().s};
    orient_track(*track_,false);
    router_settings_=map_router_settings(root);
    const auto mode=declare_parameter<std::string>("mode","moe");
    scenario_mode_=mode=="scenario";
    localizer_=std::make_unique<ScanLocalizer>(*memory_,scenario_mode_);
    if(mode!="moe"&&!scenario_mode_)throw std::runtime_error("mode must be moe or scenario");
    local_sim_clock_=declare_parameter<bool>("local_steady_sim_clock",false);
    if (local_sim_clock_ && !get_parameter("use_sim_time").as_bool())
      throw std::runtime_error("local_steady_sim_clock requires use_sim_time");
    const auto device_name=declare_parameter<std::string>("inference_device",(scenario_mode_||local_sim_clock_)?"cpu":"cuda");
    if(device_name!="cuda" && device_name!="cpu")throw std::runtime_error("inference_device must be cpu or cuda");
    const auto device=device_name=="cpu" ? InferenceDevice::cpu : InferenceDevice::cuda;
    const auto shared_path=declare_parameter<std::string>("unified_checkpoint","");
    scenario_hybrid_control_=scenario_mode_ && declare_parameter<bool>("scenario_hybrid_control",false);
    const std::string control_residual=scenario_mode_?declare_parameter<std::string>("residual_checkpoint",""):"";
    scenario_tracker_only_=scenario_hybrid_control_ && control_residual.empty();
    // The residual-free tracker covers the full course with one steering
    // law per path type. RaceTLN remains an explicit opt-in for comparisons.
    scenario_race_=scenario_mode_&&declare_parameter<bool>("scenario_race_tln",!scenario_tracker_only_);
    scenario_exit_reaccel_=scenario_mode_&&declare_parameter<bool>("scenario_exit_reaccel",false);
#ifdef ROUTERTLN_TRACKER_ONLY
    if(!scenario_tracker_only_ || scenario_race_)
      throw std::invalid_argument("tracker-only build requires scenario_hybrid_control without neural weights");
#endif
    if(scenario_tracker_only_ && !scenario_race_)
      RCLCPP_INFO(get_logger(),"Geometric tracker active (RaceTLN and control residual disabled)");
    else
      RCLCPP_INFO(get_logger(),"TLN inference device: %s",device_name.c_str());
    if(scenario_mode_&&scenario_race_){
      if(device_name!="cpu")throw std::runtime_error("scenario RaceTLN must use CPU inference");
      race_=std::make_shared<Policy>(declare_parameter<std::string>("race_checkpoint","/workspace/models/v1.5/race.pt"),InferenceDevice::cpu);
      if(race_->uses_corridor())throw std::runtime_error("scenario RaceTLN needs an unconditioned Race checkpoint");
    }
    if(!scenario_mode_){
    if(shared_path.empty()){
      race_=std::make_shared<Policy>(declare_parameter<std::string>("race_checkpoint",router_settings_.race_checkpoint),device);
      avoid_=std::make_shared<Policy>(declare_parameter<std::string>("avoid_checkpoint","/workspace/models/avoid-corridor-v2.pt"),device);
      if(race_->uses_corridor())throw std::runtime_error("Race requires an unconditioned checkpoint");
    }else{
      race_=std::make_shared<Policy>(shared_path,device);
      if(!race_->is_unified())throw std::runtime_error("unified_checkpoint requires schema 5");
      avoid_=race_;
    }
    }
    const double default_cap=scenario_tracker_only_?7.5:(scenario_mode_?3.5:3.);
    vmax_=declare_parameter<double>("max_speed",default_cap); deadline_=declare_parameter<double>("deadline_ms",25);
    router_settings_.lap_planning=declare_parameter<bool>("lap_planning",false);
    if(!(vmax_>0 && vmax_<=(scenario_tracker_only_?scenario::tracker_cruise_cap:10.) && deadline_>0 && deadline_<=150))throw std::runtime_error("invalid speed or deadline");
    router_settings_.sim_avoid_min=declare_parameter<double>("sim_avoid_min",0.);
    router_settings_.sim_avoid_max=declare_parameter<double>("sim_avoid_max",0.);
    router_settings_.sim_section_speed_profile=declare_parameter<bool>("sim_section_speed_profile",false);
    router_settings_.race_sight_speed=declare_parameter<bool>("race_sight_speed",false);
    router_settings_.race_lap_speed=declare_parameter<bool>("race_lap_speed",false);
    router_settings_.race_exit_speed=declare_parameter<bool>("race_exit_speed",false);
    router_settings_.straight_boost=declare_parameter<bool>("straight_boost",false);
    router_settings_.avoid_corridor_steer_seed=declare_parameter<bool>("avoid_corridor_steer_seed",false);
    router_settings_.avoid_policy_first=declare_parameter<bool>("avoid_policy_first",false);
    router_settings_.cluster_entry=declare_parameter<bool>("cluster_entry",false);
    router_settings_.entry_candidates=parse_entry_candidates(declare_parameter<std::string>("entry_candidates","both"));
    router_settings_.smooth_isolated_exit=declare_parameter<bool>("smooth_isolated_exit",false);
    router_settings_.shared_speed_band=declare_parameter<bool>("shared_speed_band",false);
    router_settings_.whole_lap_path=declare_parameter<bool>("whole_lap_path",false);
    router_settings_.avoid_exit_pace=declare_parameter<bool>("avoid_exit_pace",false);
    router_settings_.race_verified_pace=declare_parameter<bool>("race_verified_pace",false);
    if(router_settings_.avoid_policy_first && !router_settings_.avoid_corridor_steer_seed)
      throw std::runtime_error("Avoid policy-first requires the corridor steering fallback");
    if(router_settings_.avoid_corridor_steer_seed && !(router_settings_.lap_planning && avoid_ && avoid_->uses_corridor()))
      throw std::runtime_error("corridor steering seed requires lap planning and a corridor-conditioned Avoid policy");
    router_settings_.sim_race_only=declare_parameter<bool>("sim_race_only",false);
    router_settings_.race_brake_preview_s=declare_parameter<double>("race_brake_preview_s",.18);
    if(router_settings_.shared_speed_band)router_settings_.sim_avoid_max=vmax_;
    router_settings_.validate_sim_band(vmax_,local_sim_clock_ || declare_parameter<bool>("official_simulator",false));
    if(scenario_mode_){
      if(router_settings_.lap_planning||router_settings_.sim_section_speed_profile||router_settings_.whole_lap_path||
         router_settings_.avoid_policy_first||!shared_path.empty())throw std::runtime_error("scenario mode does not use legacy TLN/lap options");
      if(finish_.left<=0 || finish_.right<=0 || finish_.length<=0)throw std::runtime_error("scenario finish line requires map bounds and length");
      scenario::Settings cfg;
      declare_parameter<bool>("scenario_adaptive_compute",false);
      cfg.hybrid_control=scenario_hybrid_control_;
      cfg.request_period=declare_parameter<double>("scenario_period_s",scenario_tracker_only_?.065:.10);
      cfg.optional_budget_ms=declare_parameter<double>("scenario_optional_budget_ms",scenario_tracker_only_?6.:55.);
      cfg.plan_age=declare_parameter<double>("scenario_max_age_s",.55);
      cfg.lateral_accel=declare_parameter<double>("scenario_lateral_accel",scenario_tracker_only_?11.8:cfg.lateral_accel);
      cfg.accel=declare_parameter<double>("scenario_accel",scenario_tracker_only_?9.3:cfg.accel);
      cfg.brake=declare_parameter<double>("scenario_brake",scenario_tracker_only_?8.35:cfg.brake);
      cfg.position_step=declare_parameter<double>("scenario_position_step_m",.20);
      cfg.assume_passable=declare_parameter<bool>("scenario_assume_passable",false);
      cfg.visibility_enabled=declare_parameter<bool>("scenario_visibility",true);
      cfg.visibility_cost_weight=declare_parameter<double>("scenario_visibility_cost_weight",.12);
      const auto& overrides=get_node_parameters_interface()->get_parameter_overrides();
      // An explicit legacy checkpoint also preserves the existing empty/off override.
      cfg.verify_track_join=declare_parameter<bool>("scenario_verify_track_join",false);
      cfg.apply_path_delta=declare_parameter<bool>("apply_path_delta",true);
      cfg.path_reuse_mode=declare_parameter<std::string>("path_reuse_mode","legacy");
      if(cfg.path_reuse_mode!="legacy" && cfg.path_reuse_mode!="original_first" && cfg.path_reuse_mode!="geometry")
        throw std::invalid_argument("unknown path_reuse_mode");
      cfg.path_capture_prefix=declare_parameter<std::string>("path_capture_prefix","");
      cfg.path_checkpoint=declare_parameter<std::string>("path_residual_checkpoint",
        (cfg.hybrid_control || overrides.count("residual_checkpoint"))?"":"/workspace/models/v3/berlin-path-residual.pt");
      cfg.residual_checkpoint=control_residual;
      cfg.same_side_pairs=declare_parameter<bool>("scenario_same_side_pairs",scenario_tracker_only_);
      transition_options_.entry=declare_parameter<bool>("scenario_smooth_entry",scenario_tracker_only_);
      transition_options_.exit=declare_parameter<bool>("scenario_smooth_exit",scenario_tracker_only_);
      transition_options_.lateral_accel=cfg.lateral_accel;
      if(cfg.hybrid_control && !cfg.path_checkpoint.empty())
        throw std::invalid_argument("scenario_hybrid_control uses a control residual; clear path_residual_checkpoint");
      cfg.no_path_snapshot=declare_parameter<std::string>("scenario_no_path_snapshot","");
      cfg.gpu_profile=declare_parameter<std::string>("scenario_gpu_profile","");
      cfg.gate_capture=declare_parameter<std::string>("scenario_gate_capture","");
      cfg.record_path=declare_parameter<std::string>("scenario_record","");
      scenario_run_=declare_parameter<std::string>("scenario_run_id","local");
      scenario_=std::make_unique<scenario::Driver>(*track_,*memory_,cfg);
      RCLCPP_INFO(get_logger(),"scenario planner: asynchronous CUDA, CPU RaceTLN %s, deterministic Avoid tracker, control residual %s, path residual %s",scenario_race_?"enabled":"disabled",cfg.residual_checkpoint.empty()?"disabled":"enabled",cfg.path_checkpoint.empty()?"disabled":"enabled");
    }
    auto metrics=declare_parameter<std::string>("metrics","/workspace/runs/control.csv");
    std::filesystem::create_directories(std::filesystem::path(metrics).parent_path());metrics_.open(metrics);
    if(declare_parameter<bool>("trace_registration",false)){
      registration_log_.open(metrics+".registration.bin",std::ios::binary);
      if(!registration_log_)throw std::runtime_error("cannot create registration trace");
    }
    if(declare_parameter<bool>("trace_corridor",false)){
      corridor_log_.open(metrics+".corridor.jsonl");
      scan_log_.open(metrics+".receive.csv");scan_log_.precision(15);
      if(!corridor_log_ || !scan_log_)throw std::runtime_error("cannot create diagnostic trace");
    }
    if(!metrics_)throw std::runtime_error("cannot create metrics");
    metrics_<<"step,stamp,x,y,speed,mode,hazard,valid,compute_ms,steer,target_speed,collision,remembered_cells,progress_m,reason,side,plan_ready,planned_entries,plan_brake_steps";
    ControlTiming::header(metrics_);
    metrics_<<",scan_source_age_ms,pose_source_age_ms,policy_speed,lap_cap,corridor_cap,before_guard_speed,preview_brake,curve_cap,sight_cap,steering_cap,race_plan_cap,avoid_policy_steer,avoid_policy_verified,whole_lap_path_ready,cluster_evaluated,cluster_changed,exit_evaluated,exit_smoothed,yaw_rad\n";
    if(scenario_mode_){scenario_metrics_.open(metrics+".scenario.csv");if(!scenario_metrics_)throw std::runtime_error("cannot create scenario metrics");
      scenario_metrics_<<"step,stamp,epoch,generation,paths,candidate,plan_valid,plan_ms,age_ms,visible_m,base_steer,base_speed,residual_steer,residual_speed,desired_steer,desired_speed,final_steer,final_speed,reason,visibility_candidates,visibility_completed,first_visible_lead_m,response_slack_s,reveal_eta_s,race_safe_cap,race_learned_speed,track_envelope,tracking_cap,measured_steer,track_proposal_speed,track_proposal_steer,obstacle_exit,exit_increment,join_changed,residual_evaluated,transition_tested,transition_smoothed,envelope_speed_mps,required_stop_m,plan_age_limit_s,guard_preview_s,compute_level,smoothing_budget_allowed\n";}
    if(scenario_mode_){
      box_metrics_.open(metrics+".boxes.csv");
      if(!box_metrics_)throw std::runtime_error("cannot create LiDAR metrics");
      box_metrics_<<"step,stamp,epoch,x_m,y_m,yaw_rad,side_m,fit_rms_m,beam_pitch_m,fit_samples,age_s\n";
      view_=create_publisher<visualization_msgs::msg::MarkerArray>("/el/lidar_view",rclcpp::SensorDataQoS());
    }
    stop_laps_=declare_parameter<int>("stop_after_laps",0);
    drive_=create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive",1);
    debug_=create_publisher<std_msgs::msg::String>("/el/status",1);
    // DDS reception runs independently of the control timer. A slow timer
    // callback must neither starve the receiver nor refresh an old scan.
    scan_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions options;
    options.callback_group=scan_group_;
    scan_sub_=create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg){
        const double received=steady();
        {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          incoming_scans_.push_back(msg);
          while(incoming_scans_.size()>32)incoming_scans_.pop_front();
          scan_received_=received;
        }
        if(scan_log_.is_open())scan_log_<<received<<','<<rclcpp::Time(msg->header.stamp).seconds()<<'\n';
      },options);
    scan_executor_.add_callback_group(scan_group_,get_node_base_interface());
    reset_=create_service<std_srvs::srv::Trigger>("/el/reset_memory",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
      response->success=(!localizer_->locked() || (!scans_.empty() && fabs(scans_.back().pose.v)<.1));
      if(response->success){if(scenario_){scenario_->invalidate();++scenario_epoch_;scenario_clear_since_=-1;}held_scan_=-1;gap_registered_=false;finish_.reset();memory_->reset();router_.reset();localizer_->reset();scans_.clear();{std::lock_guard<std::mutex> lock(scan_mutex_);incoming_scans_.clear();scan_received_=0;}last_scan_=-1;last_progress_=-1;progress_=0;last_={};reported_fault_=false;finished_=false;}
      response->message=response->success?"memory reset":"stop vehicle before memory reset";
    });
    last_publish_=steady();watchdog_=std::thread([this]{while(alive_){std::this_thread::sleep_for(std::chrono::milliseconds(20));if(rclcpp::ok()&&steady()-last_publish_.load()>.18){try{publish({0,0});}catch(...){}}}});
    // The dedicated receiver only enqueues observations. All commands
    // and state transitions still occur on the single control executor.
    timer_=create_wall_timer(std::chrono::milliseconds(scenario_tracker_only_?2:25),[this]{
      if(scenario_tracker_only_ && last_tick_>=0){
        const double elapsed=steady()-last_tick_;
        if(elapsed<.025){
          if(!startup_ready_ || finished_)return;
          std::lock_guard<std::mutex> lock(scan_mutex_);
          if(incoming_scans_.empty())return;
          const double stamp=rclcpp::Time(incoming_scans_.back()->header.stamp).seconds();
          if(!due_on_scan(elapsed,stamp,last_scan_,held_scan_))return;
        }
      }
      tick();
    });
    scan_receiver_=std::thread([this]{
      while(alive_ && rclcpp::ok())scan_executor_.spin_once(std::chrono::milliseconds(15));
    });
    if(!scenario_mode_)RCLCPP_INFO(get_logger(),"section router: Race/Avoid TLN and latched STOP");
  }
  // ~Controller 함수는 KN_Yeon 담당 (Git 이력 기준)
  ~Controller(){alive_=false;if(scan_receiver_.joinable())scan_receiver_.join();if(watchdog_.joinable())watchdog_.join();if(rclcpp::ok())publish(stopping_);metrics_.flush();}
  // stop 함수는 KN_Yeon 담당 (Git 이력 기준)
  void stop(){
    finished_=true;
    if(scenario_tracker_only_ && steady()-last_publish_.load()<.08)
      stopping_=router_.shutdown_brake(*memory_);
    publish(stopping_);
  }
 private:
  // publish 함수는 KN_Yeon 담당 (Git 이력 기준)
  void publish(Control u){ackermann_msgs::msg::AckermannDriveStamped msg;msg.header.stamp=now();msg.drive.steering_angle=u.steer;msg.drive.speed=u.speed;drive_->publish(msg);last_publish_=steady();}
  // In the native simulator the sensor stamps and this clock share the same
  // host monotonic epoch. A stalled or queued /clock cannot hide an old scan.
  // source_now 함수는 KN_Yeon 담당 (Git 이력 기준)
  double source_now() {return local_sim_clock_ ? sim_clock_.now().seconds() : now().seconds();}
  // refuse 함수는 KN_Yeon 담당 (Git 이력 기준)
  void refuse(const char* reason){
    router_.stop(reason);
    if(!reported_fault_){
      RCLCPP_ERROR(get_logger(),"fault_stamp=%.9f control_fault=%s",source_now(),reason);
      reported_fault_=true;
    }
    last_={0,0};publish(last_);
  }
  // The watchdog continues to brake during a sensor stall. Do not clear a
  // latched safety fault, reset lap state or use a stale scan for control.
  // scan_hold 함수는 KN_Yeon 담당 (Git 이력 기준)
  void scan_hold(const char* reason){
    const double age=source_now()-last_scan_;
    if(!scenario_ || last_scan_<0 || !(age>=0 && age<=ScanLocalizer::max_recovery_s)){
      refuse(reason);return;
    }
    router_.reset_transition();
    last_={last_.steer,0};publish(last_);
    scenario_->applied(last_);
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,"braking for fresh scan: %s",reason);
  }
  // decode_scan 함수는 KN_Yeon 담당 (Git 이력 기준)
  bool decode_scan(const sensor_msgs::msg::LaserScan& msg,Scan& current){
    current.stamp=rclcpp::Time(msg.header.stamp).seconds();
    current.angle_min=msg.angle_min;current.angle_max=msg.angle_max;
    if(msg.ranges.size()<beams || !(msg.range_max>msg.range_min) || !(msg.range_max>0))return false;
    current.explicit_angles=true;current.range_max=fminf(18.f,msg.range_max);
    int good=0;
    for(int b=0;b<beams;++b){
      const size_t index=std::lround(double(b)*(msg.ranges.size()-1)/(beams-1));
      current.angles[b]=msg.angle_min+msg.angle_increment*index;
      const float r=scenario_tracker_only_ && msg.ranges.size()>=5*beams ?
        surface_range(msg.ranges,index,msg.range_min,msg.range_max) : msg.ranges[index];
      const bool valid=r>msg.range_min && (r<=msg.range_max || r==INFINITY);
      current.ranges[b]=valid?clamp(r,0,current.range_max):current.range_max;current.valid[b]=valid;good+=valid;
    }
    return good>=beams*.8;
  }
  // Visualization uses only the estimated map pose and measured returns.
  // All points already have map coordinates. No TF listener is involved.
  // show_scan 함수는 KN_Yeon 담당 (Git 이력 기준)
  void show_scan(const Scan& scan){
    const auto boxes=scenario_->lidar_tracks();
    for(const auto& b:boxes)
      box_metrics_<<step_<<','<<std::fixed<<scan.stamp<<','<<scenario_epoch_<<','<<b.x<<','<<b.y<<','<<b.yaw
                  <<','<<b.size<<','<<b.rms<<','<<b.pitch<<','<<b.samples<<','<<scan.stamp-b.stamp<<'\n';
    if(!view_->get_subscription_count())return;
    using Marker=visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray scene;
    const auto& car=scan.pose;
    auto add=[&](int type,float x,float y,float yaw,float a,float b,float h,float r,float g,float blue)->Marker&{
      auto& m=scene.markers.emplace_back();
      m.header.frame_id="map";m.id=int(scene.markers.size());m.type=type;m.action=Marker::ADD;
      m.pose.position.x=x;m.pose.position.y=y;m.pose.position.z=h/2;
      m.pose.orientation.z=sin(.5*yaw);m.pose.orientation.w=cos(.5*yaw);
      m.scale.x=a;m.scale.y=b;m.scale.z=h;
      m.color.r=r;m.color.g=g;m.color.b=blue;m.color.a=1;
      m.lifetime.nanosec=180000000;
      return m;
    };
    add(Marker::CUBE,car.x,car.y,car.yaw,.58f,.2032f,.14f,.04f,.46f,.94f);
    add(Marker::ARROW,car.x,car.y,car.yaw,.54f,.09f,.38f,.14f,.9f,1.f);
    auto& dots=add(Marker::POINTS,0,0,0,.04f,.04f,.04f,1.f,.42f,.74f);
    for(int i=0;i<beams;++i){
      if(!scan.valid[i]||scan.ranges[i]>=scan.range_max-.02f)continue;
      auto& pt=dots.points.emplace_back();
      pt.x=car.x+.27f*cosf(car.yaw)+scan.ranges[i]*cosf(car.yaw+scan.angles[i]);
      pt.y=car.y+.27f*sinf(car.yaw)+scan.ranges[i]*sinf(car.yaw+scan.angles[i]);
    }
    for(const auto& b:boxes)
      add(Marker::CUBE,b.x,b.y,b.yaw,b.size,b.size,.20f,1.f,.51f,.07f);
    view_->publish(scene);
  }
  // tick 함수는 KN_Yeon 담당 (Git 이력 기준)
  void tick(){try{
    if(finished_){last_tick_=steady();publish({0,0});return;}
    const auto tick_time=steady();
    decltype(incoming_scans_) pending_scans;
    double received;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      pending_scans=incoming_scans_;
      received=scan_received_;
    }
    const double scan_age=steady()-received;
    if(last_tick_>0 && tick_time-last_tick_>.10)
      RCLCPP_WARN(get_logger(),"control interval %.1f ms, latest scan receipt age %.1f ms",
                  (tick_time-last_tick_)*1000,scan_age*1000);
    last_tick_=tick_time;
    if (scenario_mode_ && !startup_ready_) {
      if (count_publishers("/drive") > 1) {refuse("drive_publisher_conflict"); return;}
      // The first zero command can start a cold physics bridge. Require
      // fresh, advancing source times as well as steady wall-time arrivals.
      const bool connected=drive_->get_subscription_count()>0;
      if(!connected || !startup_command_sent_ || pending_scans.empty() || scan_age>.15){
        startup_scans_.reset();
      }else{
        const double stamp=rclcpp::Time(pending_scans.back()->header.stamp).seconds();
        startup_ready_=startup_scans_.ready(received,stamp,source_now()-stamp);
      }
      startup_command_sent_=connected;
      publish({0,0});
      return;
    }
    if(pending_scans.empty() || scan_age>.15){
      if(last_scan_>=0)scan_hold("sensor_timeout");else publish({0,0});
      return;
    }
    if(count_publishers("/drive")>1){refuse("drive_publisher_conflict");RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,"multiple /drive publishers; refuse control");return;}
    const auto scan_=pending_scans.back();
    const double stamp=rclcpp::Time(scan_->header.stamp).seconds();
    if(source_now()-stamp>.15 || (local_sim_clock_ && stamp>source_now())){
      if(stamp>source_now())refuse("sensor_clock_mismatch");else scan_hold("scan_timeout");
      return;
    }
    if(stamp<=last_scan_ || stamp==held_scan_)return;
    auto begin=steady();ControlTiming timing;
    Scan current;
    if(!decode_scan(*scan_,current)){refuse("invalid_ranges");return;}
    // A callback burst may contain an intermediate frame needed for scan-to-scan
    // registration. Only the newest fresh frame is eligible for a drive command.
    if(scenario_mode_ && last_scan_>=0 && stamp-last_scan_>.15){
      // Feed queued intermediate frames only to registration. A true gap
      // has no usable intermediate data and must be handled while braking.
      for(const auto& msg:pending_scans){
        if(stamp-last_scan_<=.025 || (steady()-begin)*1000>deadline_*.5)break;
        const double intermediate=rclcpp::Time(msg->header.stamp).seconds();
        if(intermediate-last_scan_<.006 || intermediate-last_scan_>.15 ||
           stamp-intermediate<.006)continue;
        Scan bridge;
        if(decode_scan(*msg,bridge) && localizer_->update(bridge,*track_,last_))
          last_scan_=intermediate;
      }
      if(stamp-last_scan_>.15){
        const auto prior=last_;
        held_scan_=stamp;
        scan_hold("scan_interval");
        if(!reported_fault_ && source_now()-stamp<=.15 &&
           localizer_->register_after_gap(current,*track_,prior)){
          RCLCPP_WARN(get_logger(),"verified registration after %.1f ms, awaiting next scan",
                      (stamp-last_scan_)*1000);
          last_scan_=stamp;
          // Preserve the map, observed occupancy and lap counter. Invalidate
          // any plan computed before the stop; rebuild from the next scan.
          scenario_->invalidate();scenario_clear_since_=-1;
          scenario_->applied(last_);scans_.clear();
          gap_registered_=true;
        }
        return;
      }
    }
    if(registration_log_.is_open()){
      registration_log_.write(reinterpret_cast<const char*>(&current.stamp),sizeof(current.stamp));
      for(float value:{last_.steer,last_.speed,current.range_max})
        registration_log_.write(reinterpret_cast<const char*>(&value),sizeof(value));
      for(const auto* values:{&current.ranges,&current.valid,&current.angles})
        registration_log_.write(reinterpret_cast<const char*>(values->data()),beams*sizeof(float));
    }
    const bool initializing=!localizer_->locked();
    auto estimate=localizer_->update(current,*track_,last_);
    // A high yaw rate can take consecutive poses outside the map fit basin even
    // when the intervening lidar frames all agree. Only the newest accepted
    // pose may issue a drive command. Keep the last control stamp for the watchdog.
    if(!estimate && scenario_ && !initializing && stamp-last_scan_<=.15 &&
       source_now()-last_scan_<=.15){
      double bridged=last_scan_;
      for(const auto& pending:pending_scans){
        const double t=rclcpp::Time(pending->header.stamp).seconds();
        if(t<=bridged || t>=stamp)continue;
        if((steady()-begin)*1000>deadline_*.5 || source_now()-last_scan_>.15)break;
        Scan intermediate;
        if(decode_scan(*pending,intermediate) && localizer_->update(intermediate,*track_,last_))
          bridged=t;
      }
      if(bridged>last_scan_ && source_now()-last_scan_<=.15)
        estimate=localizer_->update(current,*track_,last_);
    }
    if(!estimate){
      if(!initializing){
        const std::string reason=localizer_->rejection();
        // Reject the current estimate and brake. An isolated bad registration
        // need not permanently disable a controller with a recent verified pose.
        const double last_pose_age=source_now()-last_scan_;
        if(scenario_ && last_pose_age>=0 && last_pose_age<=.15){
          // A single ambiguous longitudinal fit cannot authorize motion.
          // Brake now. Only an independently accepted subsequent scan may resume.
          router_.reset_transition();held_scan_=stamp;last_={last_.steer,0};publish(last_);
          RCLCPP_WARN(get_logger(),"holding for fresh scan after %s",reason.c_str());
          return;
        }
        if(!reported_fault_)RCLCPP_ERROR(get_logger(),"scan localizer rejected frame: %s dt=%.4f",reason.c_str(),stamp-last_scan_);
        refuse("localization_lost");
      }else publish({0,0});
      return;
    }
    held_scan_=-1;
    const State state=*estimate;current.pose=state;
    if(gap_registered_){
      router_.record_withheld_command(state);gap_registered_=false;
    }
    // Acquire global localization at rest. Only fresh tracking cycles may drive.
    if(initializing){last_scan_=stamp;publish({0,0});return;}
    timing.mark(ControlTiming::scan);
    // A geometric lap epoch from scan-localized progress, never a GT/spawner topic.
    int n=track_->closest(state);float position=track_->points[n].s;
    float length=track_->points.back().s+hypotf(track_->points.back().x-track_->points.front().x,track_->points.back().y-track_->points.front().y);
    if(scenario_&&finish_.update(state.x,state.y,track_->points[n].map_s)){
      router_.reset_transition();memory_->reset();scans_.clear();scenario_->invalidate();++scenario_epoch_;scenario_clear_since_=-1;
    }
    memory_->update(current);scans_.push_back(current);while(scans_.size()>history)scans_.pop_front();last_scan_=stamp;
    timing.mark(ControlTiming::memory);
    CorridorTrace trace;
    scenario::Action action;
    float learned_race_speed=-1,exit_increment=0;
    Control track_proposal{};
    SectionDecision result{};
    auto cycle_level=compute_.level();
    bool smoothing_budget_allowed=true;
    if(scenario_){
      compute_.enable(get_parameter("scenario_adaptive_compute").as_bool());
      if(compute_.level()!=cycle_level)scenario_->set_compute_level(compute_.level());
      cycle_level=compute_.level();
      const scenario::BeamView raw{scan_->ranges.data(),int(scan_->ranges.size()),scan_->angle_min,
                                  scan_->angle_increment,scan_->range_min,scan_->range_max};
      action=scenario_->step(*track_,*memory_,current,vmax_,raw);
      track_proposal=action.command;
      timing.mark(ControlTiming::corridor);
      const auto* envelope=scenario_tracker_only_?&action.envelope:nullptr;
      Mode proposed=Mode::Avoid;
      if(scenario_race_&&action.race_clear){
        if(scenario_clear_since_<0)scenario_clear_since_=tick_time;
        if(tick_time-scenario_clear_since_>=(envelope?envelope->race_dwell:.20)){
          auto input=observe(scans_,state,*memory_,*track_,0,0);
          auto cmd=race_->infer(input,&timing);
          const bool finite=std::isfinite(cmd.steer) && std::isfinite(cmd.speed);
          const float steer_cap=finite?scenario::race_steering_cap(cmd.steer,transition_options_.lateral_accel):0.f;
          if(envelope && (!finite || std::abs(cmd.steer)>.4f || state.v>steer_cap)){
            // Keep the geometric Avoid proposal while the vehicle is too fast
            // for the learned turn, then re-arm Race on sustained clearance.
            scenario_clear_since_=-1;
          }else if(finite){
            learned_race_speed=cmd.speed*router_settings_.race_speed_scale;
            cmd.speed=std::min({learned_race_speed,float(vmax_),action.race_speed_cap});
            // Let a fresh geometric path support acceleration on a straight
            // when both speed envelopes have room above the learned proposal.
            if(!envelope && action.valid_plan && std::abs(cmd.steer)<.16f && action.visible_m>2.5f){
              const float verified=std::min({float(vmax_),action.race_speed_cap,action.track_envelope});
              cmd.speed=std::max(cmd.speed,std::min(verified,learned_race_speed+.85f));
            }
            if(scenario_tracker_only_)
              cmd.speed=scenario_->tracker_race_speed(action,cmd,state.v);
            if(scenario_exit_reaccel_){
              const float supported=scenario_->exit_race_speed(action,cmd,state.v);
              exit_increment=supported-cmd.speed;
              cmd.speed=supported;
            }
            if(envelope)cmd.speed=std::min(cmd.speed,steer_cap);
            // Avoid the learned correction when the Race expert is in charge.
            action.base=cmd;action.correction={};action.command=cmd;action.reason="scenario_race_tln";
            proposed=Mode::Race;
          }
        }
      }else scenario_clear_since_=-1;
      const Control* tracker_fallback=nullptr;
      if(scenario_hybrid_control_ && proposed==Mode::Avoid){
        scenario_->correct_selected_avoid(action);
        if(action.residual_evaluated)tracker_fallback=&action.base;
      }
      auto smoothing=transition_options_;
      if(scenario_tracker_only_ && action.reference_lateral>0)
        smoothing.lateral_accel=action.reference_lateral;
      if(compute_.level()!=scenario::ComputeLevel::fixed){
        smoothing_budget_allowed=compute_.allow_smoothing((steady()-begin)*1000,deadline_);
        if(!smoothing_budget_allowed){smoothing.entry=false;smoothing.exit=false;}
      }
      result=router_.guard_external(*memory_,state,action.command,vmax_,.025f,action.valid_plan||proposed==Mode::Race,action.reason,proposed,tracker_fallback,
                                    scenario_tracker_only_ && proposed==Mode::Avoid,smoothing,stamp,scenario_race_ && action.obstacle_exit,
                                    envelope);
    }else result=router_.step(*track_,*memory_,state,scans_,*race_,*avoid_,vmax_,.025f,stamp,router_settings_,&timing,corridor_log_.is_open()?&trace:nullptr);
    timing.mark(ControlTiming::safety);
    auto selected=result.mode;auto candidate=result.command;bool hazard=result.blocked,valid=selected!=Mode::Emergency;
    float ms=(steady()-begin)*1000;
    const double source_time=source_now();
    const char* refusal=nullptr;
    if(ms>deadline_) refusal="deadline";
    else if(source_time-stamp>.15) refusal="scan_timeout";
    else if(local_sim_clock_ && stamp>source_time) refusal="sensor_clock_mismatch";
    if(refusal){
      if(scenario_mode_ && (std::string(refusal)=="deadline" || std::string(refusal)=="scan_timeout"))
        router_.record_withheld_command(state);
      else router_.stop(refusal);
      if(selected!=Mode::Emergency)result.reason=refusal;
      candidate={state.steer,0};selected=Mode::Emergency;valid=false;
    }
    if(last_progress_>=0){float delta=position-last_progress_;if(delta< -length/2)delta+=length;if(delta>length/2)delta-=length;if(fabs(delta)<2)progress_+=delta;}last_progress_=position;
    if(stop_laps_>0&&progress_>=length*stop_laps_){finished_=true;candidate={state.steer,0};valid=false;}
    last_=candidate;publish(candidate);
    if(scenario_){
      scenario_->applied(candidate);
      if(step_%4==0)show_scan(current);
      compute_.observe(ms,deadline_);
      if(compute_.level()!=cycle_level)scenario_->set_compute_level(compute_.level());
      scenario_metrics_<<step_<<','<<std::fixed<<stamp<<','<<scenario_epoch_<<','<<action.generation<<','<<action.hypotheses<<','<<action.chosen<<','<<action.valid_plan<<','<<action.planner_ms<<','<<action.age_ms<<','<<action.visible_m<<','<<action.base.steer<<','<<action.base.speed<<','<<action.correction.steer<<','<<action.correction.speed<<','<<action.command.steer<<','<<action.command.speed<<','<<candidate.steer<<','<<candidate.speed<<','<<result.reason<<','<<action.visibility_candidates<<','<<action.visibility_completed<<','<<action.first_visible_lead<<','<<action.response_slack<<','<<action.reveal_eta<<','<<action.race_speed_cap<<','<<learned_race_speed<<','<<action.track_envelope<<','<<action.tracking_cap<<','<<state.steer<<','<<track_proposal.speed<<','<<track_proposal.steer<<','<<action.obstacle_exit<<','<<exit_increment<<','<<action.join_changed<<','<<action.residual_evaluated<<','<<result.transition_tested<<','<<(valid && result.transition_smoothed)
        <<','<<(scenario_tracker_only_?action.envelope.speed:-1.f)<<','<<(scenario_tracker_only_?action.envelope.stop:-1.f)
        <<','<<(scenario_tracker_only_?action.envelope.plan_age:-1.f)<<','<<(scenario_tracker_only_?action.envelope.preview:-1.f)
        <<','<<scenario::compute_name(cycle_level)<<','<<smoothing_budget_allowed<<'\n';
      if(step_%40==0)scenario_metrics_.flush();
      if(valid&&selected==Mode::Avoid)scenario_->record(*memory_,current,action,scenario_run_);
    }
    if(trace.waypoint>=0){
      corridor_log_<<nlohmann::json{{"step",step_},{"stamp",stamp},{"progress",progress_},
        {"pose",{state.x,state.y,state.yaw}},{"speed",state.v},{"waypoint",trace.waypoint},
        {"brake_event",trace.brake_event},{"policy_steer",trace.policy_steer},{"preview_seed_steer",trace.preview_seed_steer},{"candidate_steer",trace.candidate_steer},
        {"brake_pose",{trace.brake_contact.x,trace.brake_contact.y,trace.brake_contact.yaw}},
        {"wide",trace.wide},{"subdivisions",trace.subdivisions},{"free_columns",trace.fine_free},{"reachable_columns",trace.fine_reachable},{"origin",trace.origin},{"free",trace.free},{"reachable",trace.reachable},
        {"first_empty",trace.first_empty},{"obstacle_cells",memory_->obstacle_cells()}}.dump()<<'\n';
    }
    metrics_<<step_<<','<<std::fixed<<stamp<<','<<state.x<<','<<state.y<<','<<state.v<<','<<(int)selected<<','<<hazard<<','<<valid<<','<<ms<<','<<candidate.steer<<','<<candidate.speed<<','<<""<<','<<memory_->occupied()<<','<<progress_<<','<<result.reason<<','<<router_.side()<<','<<router_.lap_plan().ready()<<','<<router_.lap_plan().entries()<<','<<router_.lap_plan().brake_steps();
    timing.write(metrics_);
    metrics_<<','<<(source_time-stamp)*1000<<','<<(source_time-stamp)*1000
      <<','<<result.speed_limits.policy<<','<<result.speed_limits.lap<<','<<result.speed_limits.corridor
      <<','<<result.speed_limits.before_guard<<','<<result.speed_limits.preview_brake<<','<<result.speed_limits.curve<<','<<result.speed_limits.sight<<','<<result.speed_limits.steering<<','<<result.speed_limits.planned<<','<<result.avoid_policy_steer<<','<<(valid && selected==Mode::Avoid && result.avoid_policy_verified && candidate.steer==result.avoid_policy_steer)<<','<<router_.lap_plan().has_route()<<','<<result.cluster_evaluated<<','<<result.cluster_changed<<','<<result.exit_evaluated<<','<<result.exit_smoothed<<','<<state.yaw<<'\n';
    if(finished_)metrics_.flush();
    if(step_%40==0){metrics_.flush();std_msgs::msg::String msg;
      msg.data=nlohmann::json({{"mode",(int)selected},{"hazard",hazard},{"valid",valid},{"compute_ms",ms},{"progress_m",progress_},{"finished",finished_}}).dump();debug_->publish(msg);
      RCLCPP_INFO(get_logger(),"step=%lu mode=%d v=%.2f target=%.2f progress=%.1f ms=%.2f",step_,(int)selected,state.v,candidate.speed,progress_,ms);}
    ++step_;
  }catch(const std::exception& e){refuse("control_exception");RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"control rejected: %s",e.what());}}
  std::unique_ptr<Track> track_;std::unique_ptr<Memory> memory_;std::shared_ptr<Policy> race_,avoid_;
  rclcpp::Clock sim_clock_{RCL_STEADY_TIME};
  bool local_sim_clock_=false,scenario_mode_=false,scenario_hybrid_control_=false,scenario_tracker_only_=false,scenario_race_=false,scenario_exit_reaccel_=false;
  scenario::TransitionOptions transition_options_{};
  scenario::ComputeGovernor compute_;
  double scenario_clear_since_=-1;
  std::unique_ptr<scenario::Driver> scenario_;std::string scenario_run_;uint64_t scenario_epoch_=1;
  std::ofstream scenario_metrics_,box_metrics_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr view_;
  double held_scan_=-1;
  bool gap_registered_=false;
  LapEpoch finish_;
  bool startup_ready_=false, startup_command_sent_=false;
  StartupScans startup_scans_;
  SectionRouter router_;RouterSettings router_settings_;double vmax_=0,deadline_=0,last_scan_=-1,scan_received_=0;Control last_;
  std::unique_ptr<ScanLocalizer> localizer_;std::deque<Scan> scans_;std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> incoming_scans_;
  double last_tick_=-1;
  std::mutex scan_mutex_;
  rclcpp::CallbackGroup::SharedPtr scan_group_;
  rclcpp::executors::SingleThreadedExecutor scan_executor_;
  std::thread scan_receiver_;
  Control stopping_{};
  int stop_laps_=0;bool finished_=false,reported_fault_=false;uint64_t step_=0;float progress_=0,last_progress_=-1;
  std::ofstream metrics_,corridor_log_,scan_log_,registration_log_;std::atomic<bool> alive_{true};std::atomic<double> last_publish_{0};std::thread watchdog_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_;rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;rclcpp::TimerBase::SharedPtr timer_;
};
static volatile std::sig_atomic_t stop_requested=0;
// request_stop 함수는 KN_Yeon 담당 (Git 이력 기준)
static void request_stop(int){stop_requested=1;}
// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc,char** argv){
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,request_stop);std::signal(SIGTERM,request_stop);
  try{auto node=std::make_shared<Controller>();rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
    while(rclcpp::ok()&&!stop_requested){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    node->stop();executor.remove_node(node);node.reset();rclcpp::shutdown();return 0;
  }catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 1;}
}
