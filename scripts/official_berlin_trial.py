"""Run inside a sourced ROS Humble race_stack container with a CUDA controller build."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, String
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.qos import qos_profile_sensor_data
from race_manager.track import Track


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["v15", "v3"])
    parser.add_argument("count", type=int, choices=[1, 3, 5])
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--full-duration", action="store_true", help="continue after lap 10 through 180 seconds")
    parser.add_argument("--residual-checkpoint", type=Path, help="RCN1 or RCN2 weights for the v3 tracker")
    parser.add_argument("--latency-window", type=float, help="short diagnostic window in driving seconds, reported separately from duration runs")
    parser.add_argument("--trace-spawner", action="store_true", help="time the installed spawner callbacks and publications in a diagnostic run")
    parser.add_argument("--gate-capture", action="store_true", help="record sensor features for offline calibration")
    parser.add_argument("--path-residual-checkpoint", type=Path, help="same-side lateral path model")
    parser.add_argument("--hybrid-control", choices=["residual", "tracker"],
                        help="RaceTLN on clear track, geometric Avoid with or without a guarded control residual")
    parser.add_argument("--adaptive-compute", choices=["on", "off"], help="adapt optional scenario work to control latency")
    parser.add_argument("--same-side-pairs", choices=["on", "off"],
                        help="compare paired obstacle paths in the v3 tracker")
    parser.add_argument("--transition-smoothing", choices=["off","entry","exit","both"],
                        help="compare steering transitions; tracker defaults to both")
    parser.add_argument("--controller-default", action="store_true", help="exercise deployed v3 checkpoint defaults")
    parser.add_argument("--path-reuse-mode", choices=["legacy","original_first","geometry"], default="legacy")
    parser.add_argument("--verify-track-join", action="store_true", help="check closed-loop entry into obstacle bypass paths")
    parser.add_argument("--exit-reaccel", action="store_true", help="enable bounded reacceleration after a sensor-confirmed pass")
    parser.add_argument("--zero-path-delta",action="store_true",help="keep inference and safety checks, apply zero lateral displacement")
    parser.add_argument("--capture-path-decisions",action="store_true",help="save same-state inputs for nonzero proposals that were accepted")
    parser.add_argument("--external-race-stack", action="store_true",
                        help="observe an independently launched simulator and official race manager")
    parser.add_argument("--trace-registration", action="store_true", help="capture controller scan inputs for deterministic localization replay")
    parser.add_argument("--max-speed",type=float,help="tracker default 9.0 m/s, other profiles 3.5 m/s")
    parser.add_argument("--competition-window", action="store_true", help="score through 180 s or lap 10, including resumable stops")
    parser.add_argument("--start-file", type=Path, help="preselected off-path poses; requires an active rosbag recorder")
    parser.add_argument("--lidar-noise", action="store_true", help="feed the evaluation-only perturbed lidar to the controller")
    parser.add_argument("--final-session", action="store_true",
                        help="use the final scorer clock starting at the first line crossing")
    args = parser.parse_args()
    if args.final_session and (not args.competition_window or not args.external_race_stack or
                               args.full_duration or args.start_file or args.latency_window):
        parser.error("--final-session needs the external competition window at the configured start")
    if args.max_speed is None:
        args.max_speed=9.0 if args.hybrid_control=="tracker" else 3.5
    if args.hybrid_control=="tracker" and not 0 < args.max_speed <= 9:
        parser.error("tracker max-speed must be in (0, 9]")
    if not 0 < args.max_speed <= 10:
        parser.error("max-speed must be in (0, 10]")
    if args.external_race_stack and args.trace_spawner:
        parser.error("external race stack cannot use in-process spawner tracing")
    if args.latency_window is not None and not 0 < args.latency_window < 180:
        parser.error("latency-window must be between zero and 180 seconds")
    if args.adaptive_compute is not None and args.mode != "v3":
        parser.error("adaptive-compute requires v3")
    if args.same_side_pairs is not None and (args.mode != "v3" or args.hybrid_control != "tracker"):
        parser.error("same-side-pairs requires v3 tracker")
    if args.transition_smoothing is not None and args.mode != "v3":
        parser.error("transition-smoothing requires v3")
    if args.same_side_pairs is None and args.hybrid_control == "tracker":
        args.same_side_pairs = "on"
    if args.transition_smoothing is None and args.hybrid_control == "tracker":
        args.transition_smoothing = "both"
    if args.hybrid_control:
        if args.mode != "v3" or args.controller_default or args.path_residual_checkpoint:
            parser.error("hybrid-control requires v3 with control checkpoints only")
        if args.hybrid_control == "tracker" and args.residual_checkpoint:
            parser.error("hybrid-control tracker runs with the control residual disabled")
        if args.hybrid_control == "residual" and not args.residual_checkpoint:
            args.residual_checkpoint = Path(__file__).resolve().parents[1] / "models/v3/berlin.rcn"
    if args.exit_reaccel and args.mode != "v3":
        parser.error("exit-reaccel requires v3")
    if args.path_reuse_mode!="legacy" and (not args.path_residual_checkpoint or args.zero_path_delta or args.capture_path_decisions):
        parser.error("original-first modes require a path checkpoint and use request profiling instead of legacy captures")
    if (args.zero_path_delta or args.capture_path_decisions) and not args.path_residual_checkpoint:
        parser.error("path ablation/capture requires --path-residual-checkpoint")
    if args.controller_default and (args.mode!="v3" or args.residual_checkpoint or args.path_residual_checkpoint):
        parser.error("controller-default requires v3 with no explicit checkpoints")
    if args.path_residual_checkpoint and (args.residual_checkpoint or args.mode!="v3" or not args.path_residual_checkpoint.is_file()):
        parser.error("path residual requires v3, a readable path model and no control residual")
    if args.residual_checkpoint and (args.mode != "v3" or not args.residual_checkpoint.is_file()):
        parser.error("residual-checkpoint requires v3 and a readable weight file")
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    wp = "/workspace/maps/berlin/global_waypoints.json"
    cfg = None if args.external_race_stack else str(Path(get_package_share_directory("race_manager")) / "config/race_manager_params.yaml")
    track = Track(wp)
    processes = []
    def launch(name, cmd):
        with (out / (name+".log")).open("w") as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name,proc))

    rclpy.init()
    node = rclpy.create_node("external_trial_observer")
    layouts, laps, passages = [], [], []
    poses=[]
    pose_samples=[]
    odom = last_layout = first_s = prev_s = first_drive = last_motion = None
    scan_seen = False
    previous_layout_rx = previous_layout_source = None
    observed_heading = None
    last_speed = 0.
    slow_since = None
    longest_slow_s = 0.
    hit = None
    def layout(msg):
        nonlocal last_layout, first_s, previous_layout_rx, previous_layout_source
        now = time.time()
        source = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        prior_rx, prior_source = previous_layout_rx, previous_layout_source
        previous_layout_rx, previous_layout_source = now, source
        boxes = [(p.position.x,p.position.y,p.orientation.z,p.orientation.w) for p in msg.poses]
        if boxes == last_layout:
            return
        layouts.append(dict(t=now,monotonic_s=time.monotonic(),boxes=boxes,source=source,previous_rx=prior_rx,previous_source=prior_source))
        last_layout = boxes
        start_s = prev_s if prev_s is not None else 0.
        if boxes:
            stations = [track.nearest_s(x,y) for x,y,_,_ in boxes]
            first_s = min(stations, key=lambda s:(s-start_s)%track.length)

    timing = {"scan": [], "odom": [], "drive": []}
    def arrival(topic, msg):
        if args.external_race_stack:
            stamp = msg.header.stamp
            timing[topic].append((time.monotonic_ns(), time.time_ns(),
                                  stamp.sec * 1_000_000_000 + stamp.nanosec))
    def pose(msg):
        nonlocal odom, prev_s, first_s, last_motion, last_speed, slow_since, longest_slow_s
        arrival("odom", msg)
        nonlocal observed_heading
        q = msg.pose.pose.orientation
        observed_heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        p = msg.pose.pose.position
        odom = (p.x,p.y)
        t=time.time()
        if not poses or t-poses[-1][0]>=.05:
            poses.append((t,*odom))
            pose_samples.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, float(msg.twist.twist.linear.x)))
        s = track.nearest_s(*odom)
        if prev_s is not None and first_s is not None:
            delta = track.arc_delta(prev_s,s)
            if 0 < delta < 1.5 and 0 < (first_s-prev_s)%track.length <= delta+1e-5:
                passages.append(dict(layout=len(layouts)-1,t=time.time(),station=first_s))
                first_s = None
        prev_s = s
        last_speed = abs(msg.twist.twist.linear.x)
        if last_speed > .12:
            last_motion = time.monotonic()
            slow_since = None
        elif last_motion is not None and first_drive is not None:
            now = time.monotonic()
            if slow_since is None:
                slow_since = now
            longest_slow_s = max(longest_slow_s, now-slow_since)
    def drive(msg):
        nonlocal first_drive
        if args.external_race_stack:
            timing["drive"].append((time.monotonic_ns(), time.time_ns(), msg.drive.speed))
        if msg.drive.speed > .05 and first_drive is None:
            first_drive=time.monotonic()
    def collision(msg):
        nonlocal hit
        if msg.data in ("obstacle","wall"):
            hit=msg.data
    def scan(msg):
        nonlocal scan_seen
        arrival("scan", msg)
        scan_seen=True
    node.create_subscription(PoseArray,"/sim/obstacles",layout,10)
    node.create_subscription(Odometry,"/car_state/odom_GT",pose,10)
    node.create_subscription(Int32,"/sim/lap_count",lambda m:laps.append(dict(lap=m.data,t=time.time(),monotonic_s=time.monotonic())),10)
    node.create_subscription(String,"/sim/collision",collision,10)
    node.create_subscription(AckermannDriveStamped,"/drive",drive,10)
    node.create_subscription(LaserScan,"/scan",scan,qos_profile_sensor_data)
    def spin():
        rclpy.spin_once(node,timeout_sec=.05)
        for name,proc in processes:
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited {proc.returncode}")
    base=["--ros-args","--params-file",cfg,"-p",f"waypoints_file:={wp}","-p",f"seed:={args.seed}"]
    try:
        if not args.external_race_stack:
            launch("bridge",["bash","/workspace/scripts/run_sim.sh"])
            spawner = ["ros2","run","race_manager","obstacle_spawner"]
            if args.trace_spawner:
                probe = Path(__file__).resolve().parents[1]/"experiments/berlin-official/trace_spawner.py"
                spawner = ["python3",str(probe),str(out/"spawner-trace.jsonl")]
            launch("spawner",[*spawner,*base,"-p",f"num_obstacles:={args.count}"])
            launch("scorer",["ros2","run","race_manager","scorer",*base,"-p","map_name:=berlin","-p",f"log_dir:={out}"])
        start=time.monotonic()
        # The official spawner can publish fewer boxes when its clearance rule binds.
        def layout_ready():
            if not last_layout:
                return False
            if args.external_race_stack:
                return len(last_layout) <= args.count
            return len(last_layout) == args.count

        while not (scan_seen and odom and layout_ready()):
            spin()
            if time.monotonic()-start>90:
                raise RuntimeError(f"setup timeout: scan={scan_seen} odom={odom} layout={last_layout}")
        if args.start_file:
            item=json.loads(args.start_file.read_text())[str(args.seed)]
            if item["count"] != args.count:
                raise ValueError("start file obstacle count mismatch")
            index,target=item["candidate"],item["requested"]
            pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
            deadline = time.monotonic()+12
            while (pub.get_subscription_count()<2 or not any("recorder" in sub.node_name for sub in node.get_subscriptions_info_by_topic("/initialpose"))):
                spin()
                if time.monotonic()>deadline:
                    raise RuntimeError("initialpose subscriber discovery timed out")
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = target["x"], target["y"]
            msg.pose.pose.orientation.z = math.sin(target["yaw"]/2)
            msg.pose.pose.orientation.w = math.cos(target["yaw"]/2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = .25
            msg.pose.covariance[35] = math.radians(15)**2
            sent = time.time()
            pub.publish(msg)
            while True:
                spin()
                pose_error = math.dist(odom, (target["x"],target["y"]))
                yaw_error = math.remainder(observed_heading - target["yaw"],2*math.pi)
                if pose_error<.04 and abs(yaw_error)<math.radians(2):
                    break
                if time.monotonic()>deadline:
                    raise RuntimeError(f"requested start not confirmed: {pose_error=} {yaw_error=}")
            (out/"start-pose.json").write_text(json.dumps(dict(candidate=index,requested=target,
                observed_xy=odom,observed_yaw=observed_heading,xy_error_m=pose_error,yaw_error_rad=yaw_error,
                setup_obstacle_clearance_center_m=min((math.hypot(odom[0]-b[0],odom[1]-b[1]) for b in last_layout),default=None),
                sent_wall_s=sent,confirmed_wall_s=time.time()),indent=2))
        params = dict(mode="scenario" if args.mode=="v3" else "moe",inference_device="cpu",
                      max_speed=args.max_speed,deadline_ms=25.0,map_dir="/workspace/maps/berlin",
                      race_checkpoint="/workspace/models/v1.5/race.pt",metrics=str(out/"control.csv"))
        if args.mode=="v3":
            if args.adaptive_compute is not None:
                params["scenario_adaptive_compute"] = args.adaptive_compute == "on"
            if args.same_side_pairs is not None:
                params["scenario_same_side_pairs"] = args.same_side_pairs == "on"
            if args.transition_smoothing is not None:
                params["scenario_smooth_entry"] = args.transition_smoothing in ("entry","both")
                params["scenario_smooth_exit"] = args.transition_smoothing in ("exit","both")
            if args.hybrid_control:
                params["scenario_hybrid_control"] = True
            if not args.controller_default:
                params["residual_checkpoint"]=str(args.residual_checkpoint.resolve()) if args.residual_checkpoint else ""
            if args.path_residual_checkpoint:
                params["path_residual_checkpoint"]=str(args.path_residual_checkpoint.resolve())
                params["path_reuse_mode"]=args.path_reuse_mode
                params["apply_path_delta"]=not args.zero_path_delta
                if args.capture_path_decisions:
                    params["path_capture_prefix"]=str(out/"decision")
            if args.verify_track_join:
                params["scenario_verify_track_join"]=True
            if args.exit_reaccel:
                params["scenario_exit_reaccel"]=True
            params["scenario_gpu_profile"]=str(out/"gpu.csv")
            if args.gate_capture:
                params["scenario_gate_capture"]=str(out/"features.jsonl")
            params["scenario_no_path_snapshot"]=str(out/"no_path.json")
        if args.mode=="v15":
            params.update(official_simulator=True,avoid_checkpoint="/workspace/models/v1.5/avoid.pt",
                          lap_planning=True,sim_section_speed_profile=True,sim_race_only=True,
                          sim_avoid_min=2.7,sim_avoid_max=3.5,straight_boost=True,
                          avoid_corridor_steer_seed=True,avoid_policy_first=True,
                          shared_speed_band=True,whole_lap_path=True,avoid_exit_pace=True,
                          cluster_entry=True,entry_candidates="both")
        if args.trace_registration:
            params["trace_registration"]=True
        cmd=["/build/el_controller","--ros-args"]
        for k,v in params.items():
            if v=="":  # ROS CLI requires explicit quotes to denote an empty string.
                v="''"
            cmd.extend(["-p",f"{k}:={str(v).lower() if isinstance(v,bool) else v}"])
        (out/"settings.json").write_text(json.dumps(params,indent=2))
        artifacts = {"/build/el_controller": hashlib.sha256(Path(cmd[0]).read_bytes()).hexdigest()}
        if args.residual_checkpoint:
            artifacts[str(args.residual_checkpoint)] = hashlib.sha256(args.residual_checkpoint.read_bytes()).hexdigest()
        if args.path_residual_checkpoint:
            artifacts[str(args.path_residual_checkpoint)] = hashlib.sha256(args.path_residual_checkpoint.read_bytes()).hexdigest()
        (out / "artifacts.json").write_text(json.dumps(dict(seed=args.seed, obstacle_count=args.count,
            files=artifacts), indent=2))
        noisy_seen=[]
        if args.lidar_noise:
            launch("lidar-noise",["python3","/workspace/experiments/berlin-official/noisy_scan.py",str(args.seed)])
            node.create_subscription(LaserScan,"/evaluation/scan_noise",lambda m:noisy_seen.append(m.header.stamp.sec),qos_profile_sensor_data)
            noise_start=time.monotonic()
            while not noisy_seen:
                spin()
                if time.monotonic()-noise_start>20:raise RuntimeError("no noisy scan received")
            cmd.extend(["-r","/scan:=/evaluation/scan_noise"])
        start_heading=observed_heading
        launch("controller",cmd)
        started=time.monotonic()
        while True:
            spin()
            now=time.monotonic()
            if hit and not args.competition_window:
                reason=hit
                break
            if not args.full_duration and laps and laps[-1]["lap"]>=10:
                reason="ten_laps"
                break
            if first_drive is not None:
                if args.latency_window is not None and now-first_drive >= args.latency_window:
                    reason="latency_window"
                    break
                clock_start = first_drive
                if args.final_session and laps and laps[0]["lap"] == 0:
                    clock_start = laps[0]["monotonic_s"]
                if now-clock_start>=180:
                    reason="duration"
                    break
                if not args.competition_window and now-max(last_motion or first_drive,first_drive)>6:
                    reason="stopped"
                    break
            elif now-started >= (180 if args.competition_window else 35):
                reason="no_start"
                break
        for _ in range(20):
            rclpy.spin_once(node,timeout_sec=.01)
        (out/"observations.json").write_text(json.dumps(dict(reason=reason,first_drive_monotonic_s=first_drive,end_monotonic_s=now,elapsed_s=now-(first_drive or started),
            longest_slow_s=longest_slow_s,full_duration=args.full_duration,latency_window=args.latency_window,
            noisy_scan_frames=len(noisy_seen),start_heading=start_heading,
            poses=poses,pose_samples=pose_samples,layouts=layouts,lap_events=laps,first_obstacle_station_passages=passages,final_speed=last_speed),indent=2))
        if args.external_race_stack:
            (out/"sensor-arrivals.json").write_text(json.dumps(timing))
        print(out.name,reason,len(laps),len(layouts),flush=True)
    finally:
        for _,proc in reversed(processes):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
        for _,proc in reversed(processes):
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
