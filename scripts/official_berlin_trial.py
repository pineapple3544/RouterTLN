"""Run inside a sourced ROS Humble race_stack container with a CUDA controller build."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

# final_session_result 함수는 KN_Yeon 담당
def final_session_result(result):
    """Use only the official scorer's session counts and clock, never cumulative laps."""
    try:
        race = json.loads(result.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        # The scorer publishes the lap event before replacing its JSON file.
        return None, False
    if any(session["lap_count"] >= 10 for session in race["sessions"]):
        return "ten_laps", True
    if race["finished_at"] is not None and race["finished_at"] >= 180:
        return "duration", True
    return None, race["timing_started_epoch"] is not None


# FinalSessionWindow 클래스는 KN_Yeon 담당
class FinalSessionWindow:
    """Observe one fresh demo/benchmark run. A reset never restarts its timer."""

    # __init__ 함수는 KN_Yeon 담당
    def __init__(self, folder, started):
        self.folder = folder
        self.started = started
        self.crossing = None
        self.result = None
        self.next_read = started

    # poll 함수는 KN_Yeon 담당
    def poll(self, now, laps):
        if laps and laps[0]["lap"] == 0:
            self.crossing = laps[0]["monotonic_s"]
        # Re-read at the deadline even if a poll just saw nine laps.
        expired = self.crossing is not None and now - self.crossing >= 180
        if now >= self.next_read or expired:
            self.next_read = now + 0.05
            if self.result is None:
                self.result = next(self.folder.glob("race_result*.json"), None)
            if self.result is not None:
                reason, timed = final_session_result(self.result)
                if reason:
                    return reason
                if timed and self.crossing is None:
                    # Missed lap zero. The scorer still reports expiry at 180 s.
                    self.crossing = now
        if expired:
            return "duration"
        if self.crossing is None and now - self.started >= 180:
            return "no_start"
        return None


# main 함수는 KN_Yeon 담당 (Git 이력 기준)
def main():
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Int32, String
    from ackermann_msgs.msg import AckermannDriveStamped
    from rclpy.qos import qos_profile_sensor_data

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
                        help="tracker uses one geometric controller on all sections, residual selects the legacy hybrid")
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
                        help="stop at ten laps in one official session or 180 s from the first crossing")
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
    processes = []
    # launch 함수는 KN_Yeon 담당 (Git 이력 기준)
    def launch(name, cmd):
        with (out / (name+".log")).open("w") as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name,proc))

    rclpy.init()
    node = rclpy.create_node("external_trial_observer")
    laps, graphs = [], []
    first_drive = last_motion = hit = None
    scan_seen = False
    timing = {"scan": [], "drive": []}

    # drive 함수는 KN_Yeon 담당 (Git 이력 기준)
    def drive(msg):
        nonlocal first_drive, last_motion
        if args.external_race_stack:
            timing["drive"].append((time.monotonic_ns(), time.time_ns(), msg.drive.speed))
        if msg.drive.speed > .05:
            last_motion = time.monotonic()
            if first_drive is None:
                first_drive = last_motion

    # graph_snapshot 함수는 KN_Yeon 담당 (Git 이력 기준)
    def graph_snapshot():
        # Record topic names only, after the controller is already moving.
        nodes = ["el_native_controller", "external_trial_observer"]
        if args.lidar_noise:
            nodes.append("eval_lidar_noise")
        snapshot = {}
        # Optional display uses a private, empty TF namespace and pre-projected markers.
        display_nodes = [name for name, ns in node.get_node_names_and_namespaces()
                         if ns == "/" and (name in ("rviz", "rviz2", "manual_relocalization")
                                           or name.startswith("transform_listener_impl_"))]
        if display_nodes:
            nodes += display_nodes
            snapshot["display_publishers"] = {
                topic: sorted(p.node_name for p in node.get_publishers_info_by_topic(topic))
                for topic in ("/map", "/el/lidar_view", "/el/display_tf", "/el/display_tf_static")}

        for name in nodes:
            subs = node.get_subscriber_names_and_types_by_node(name, "/")
            pubs = node.get_publisher_names_and_types_by_node(name, "/")
            snapshot[name] = dict(subscribed=sorted(t for t,_ in subs),
                                  published=sorted(t for t,_ in pubs))
        snapshot["drive_publishers"] = sorted(p.node_name for p in node.get_publishers_info_by_topic("/drive"))
        snapshot["scan_publishers"] = sorted(p.node_name for p in node.get_publishers_info_by_topic("/evaluation/scan_noise"))
        snapshot["raw_scan_publishers"] = sorted(p.node_name for p in node.get_publishers_info_by_topic("/scan"))
        markers = "/sim/obstacles/markers"
        if any(markers in snapshot.get(name, {}).get("subscribed", []) for name in display_nodes):
            snapshot["display_publishers"][markers] = sorted(
                p.node_name for p in node.get_publishers_info_by_topic(markers))
        graphs.append(snapshot)

    # collision 함수는 KN_Yeon 담당 (Git 이력 기준)
    def collision(msg):
        nonlocal hit
        if msg.data in ("obstacle","wall"):
            hit=msg.data
    # scan 함수는 KN_Yeon 담당 (Git 이력 기준)
    def scan(msg):
        nonlocal scan_seen
        if args.external_race_stack:
            stamp = msg.header.stamp
            timing["scan"].append((time.monotonic_ns(), time.time_ns(),
                                   stamp.sec * 1_000_000_000 + stamp.nanosec))
        scan_seen=True
    node.create_subscription(Int32,"/sim/lap_count",lambda m:laps.append(dict(lap=m.data,t=time.time(),monotonic_s=time.monotonic())),10)
    if not args.competition_window:
        node.create_subscription(String,"/sim/collision",collision,10)
    node.create_subscription(AckermannDriveStamped,"/drive",drive,10)
    node.create_subscription(LaserScan,"/scan",scan,qos_profile_sensor_data)
    # spin 함수는 KN_Yeon 담당 (Git 이력 기준)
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
        # The course bridge and scorer initialize independently. No position,
        # layout or TF sample is needed to release the controller.
        while not (scan_seen and node.count_publishers("/sim/lap_count")):
            spin()
            if time.monotonic()-start>90:
                raise RuntimeError("setup timeout waiting for scanner and official scorer")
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
            # Historical off-path diagnostic only (forbidden with --final-session).
            # Log the request without claiming a simulator pose confirmation.
            until = time.monotonic()+.8
            while time.monotonic()<until:
                spin()
            (out/"start-pose.json").write_text(json.dumps(dict(candidate=index,
                requested=target, sent_wall_s=sent), indent=2))
        params = dict(mode="scenario" if args.mode=="v3" else "moe",inference_device="cpu",
                      max_speed=args.max_speed,deadline_ms=25.0,map_dir="/workspace/maps/berlin",
                      metrics=str(out/"control.csv"))
        if args.hybrid_control == "tracker":
            params["scenario_race_tln"] = False
        else:
            params["race_checkpoint"] = "/workspace/models/v1.5/race.pt"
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
        launch("controller",cmd)
        started=time.monotonic()
        # demo.py and final_panel.py both write race_result*.json beside drive/.
        window = FinalSessionWindow(out.parent, started) if args.final_session else None
        while True:
            spin()
            now=time.monotonic()
            if hit and not args.competition_window:
                reason=hit
                break
            if window is not None:
                if first_drive is not None and len(graphs)<3 and now-first_drive >= (5, 40, 80)[len(graphs)]:
                    graph_snapshot()
                reason = window.poll(now, laps)
                if reason:
                    break
                continue
            if not args.full_duration and laps and laps[-1]["lap"]>=10:
                reason="ten_laps"
                break
            if first_drive is not None:
                if args.latency_window is not None and now-first_drive >= args.latency_window:
                    reason="latency_window"
                    break
                if now-first_drive>=180:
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
        observations = dict(reason=reason,first_drive_monotonic_s=first_drive,
            end_monotonic_s=now,elapsed_s=now-(first_drive or started),
            full_duration=args.full_duration,latency_window=args.latency_window,
            lidar_noise=args.lidar_noise,noisy_scan_frames=len(noisy_seen),lap_events=laps,
            pose_source="scan_matching",ros_graph=graphs)
        if args.external_race_stack:
            (out/"sensor-arrivals.json").write_text(json.dumps(timing))
        print(out.name,reason,len(laps),flush=True)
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

    # Post-run telemetry from the controller's own scan matching only.
    poses, pose_samples = [], []
    slow_since = None
    longest_slow_s = 0.
    heading = None
    with (out/"control.csv").open() as controls:
        for row in csv.DictReader(controls):
            t, speed = float(row["stamp"]), float(row["speed"])
            if heading is None:
                heading = float(row["yaw_rad"])
            if not poses or t-poses[-1][0]>=.05:
                poses.append([t,float(row["x"]),float(row["y"])])
                pose_samples.append([t,speed])
            if abs(speed)>.12:
                slow_since = None
            elif slow_since is None:
                slow_since = t
            else:
                longest_slow_s = max(longest_slow_s,t-slow_since)
    observations.update(poses=poses,pose_samples=pose_samples,start_heading=heading,
                        longest_slow_s=longest_slow_s)
    (out/"observations.json").write_text(json.dumps(observations,indent=2,allow_nan=False))


if __name__=="__main__":
    main()
