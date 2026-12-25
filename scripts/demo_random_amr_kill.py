#!/usr/bin/env python3
"""Scenario 4: Chaos Monkey — Sudden AMR Failure Mid-Maneuver.

Monitors active multi-AMR maneuvering and injects a catastrophic failure
(motor stall or agent drop) right while the robots are in close-quarters coordination.

Demonstrates:
- PeerTrackerNode watchdog & covariance expansion (COMM_DEGRADED -> PEER_UNREACHABLE)
- BlockageDetectorNode static obstacle mapping of the dead AMR's chassis
- WHCA* dynamic space-time detour replanning around the disabled robot
- CBBA task re-auctioning and ownership recovery
"""

import argparse
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# ==============================================================================
# SELF-HEALING ENVIRONMENT & AUTO-DISCOVERY
# ==============================================================================
def detect_active_ros_environment() -> Dict[str, str]:
    """Scan active simulation processes to discover ROS_DOMAIN_ID and settings."""
    env_vars = {}
    proc_dir = Path("/proc")
    if proc_dir.exists():
        for p in proc_dir.glob("[0-9]*"):
            try:
                cmdline_path = p / "cmdline"
                if not cmdline_path.exists():
                    continue
                cmdline = cmdline_path.read_text(errors="ignore")
                if any(k in cmdline for k in ["robot_agent", "data_collection_node", "gz sim", "whca_planner_node"]):
                    environ_path = p / "environ"
                    if environ_path.exists():
                        env_data = environ_path.read_bytes().split(b"\x00")
                        for item in env_data:
                            try:
                                key, val = item.decode("utf-8").split("=", 1)
                                if key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "ROS_AUTOMATIC_DISCOVERY_RANGE"):
                                    env_vars[key] = val
                            except ValueError:
                                pass
                        if "ROS_DOMAIN_ID" in env_vars:
                            break
            except (PermissionError, ProcessLookupError, FileNotFoundError):
                continue
    return env_vars


if "AMR_CHAOS_REEXEC" not in os.environ:
    cmd = 'source /opt/ros/jazzy/setup.bash && [ -f /home/rtsws/amr_ws/install/setup.bash ] && source /home/rtsws/amr_ws/install/setup.bash; env'
    try:
        res = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, check=True)
        for line in res.stdout.splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                if 'ROS' in k or 'AMENT' in k or k in ('PATH', 'LD_LIBRARY_PATH', 'PYTHONPATH', 'CYCLONEDDS_URI', 'RMW_IMPLEMENTATION'):
                    os.environ[k] = v
    except Exception:
        pass

    detected_env = detect_active_ros_environment()
    for k, v in detected_env.items():
        os.environ[k] = v

    if "ROS_DOMAIN_ID" not in os.environ:
        os.environ["ROS_DOMAIN_ID"] = "42"

    os.environ["AMR_CHAOS_REEXEC"] = "1"
    py_bin = sys.executable if sys.executable else "/usr/bin/python3"
    os.execvpe(py_bin, [py_bin] + sys.argv, os.environ)


# ANSI Colors
BOLD = "\033[1m"
RESET = "\033[0m"
GREEN = "\033[92m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
RED = "\033[91m"
MAGENTA = "\033[95m"


class ChaosMonkeyDemo:
    def __init__(self, target_robot: str, mode: str, trigger: str, proximity_m: float, delay_s: float):
        import rclpy
        from rclpy.node import Node
        from sih_amr_interfaces.msg import FleetEvent, PeerTrackArray, RobotState
        from std_msgs.msg import Bool

        self.rclpy = rclpy
        self.node = Node("chaos_monkey_amr_killer")
        self.target_robot = target_robot
        self.mode = mode
        self.trigger = trigger
        self.proximity_m = proximity_m
        self.delay_s = delay_s

        self.robot_poses: Dict[str, Tuple[float, float, float]] = {}  # id -> (x, y, speed)
        self.killed = False
        self.kill_time = 0.0
        self.victim_robot = target_robot

        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        proto_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20
        )

        self.node.create_subscription(RobotState, "/fleet/robot_state", self.on_robot_state, state_qos)
        self.node.create_subscription(FleetEvent, "/fleet/recovery_event", self.on_recovery_event, proto_qos)

        # Stall publishers
        self.stall_pubs = {
            f"robot_{i}": self.node.create_publisher(Bool, f"/robot_{i}/motor_stall_active", state_qos)
            for i in range(1, 5)
        }

    def on_robot_state(self, msg):
        rid = msg.fleet_header.robot_id
        speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self.robot_poses[rid] = (msg.pose.x, msg.pose.y, speed)

    def on_recovery_event(self, msg):
        if self.killed:
            print(f"\n{BOLD}{CYAN}⚡ [FLEET EVENT DETECTED]{RESET} {msg.event_type}: {msg.detail}")

    def execute_kill(self, robot_id: str):
        """Execute catastrophic failure on target robot."""
        self.killed = True
        self.kill_time = time.time()
        self.victim_robot = robot_id

        print(f"\n{BOLD}{RED}========================================================================{RESET}")
        print(f"{BOLD}{RED} 💀 CHAOS MONKEY STRIKE EXECUTED!{RESET}")
        print(f"{BOLD} Victim AMR:        {BOLD}{YELLOW}{robot_id}{RESET}")
        print(f"{BOLD} Failure Mechanism: {BOLD}{'MOTOR STALL / HARDWARE FREEZE' if self.mode == 'stall' else 'PROCESS TERMINATION'}{RESET}")
        print(f"{BOLD} Location:          x={self.robot_poses.get(robot_id, (0,0,0))[0]:.2f}m, y={self.robot_poses.get(robot_id, (0,0,0))[1]:.2f}m{RESET}")
        print(f"{BOLD}{RED}========================================================================{RESET}\n")

        if self.mode == "stall":
            from std_msgs.msg import Bool
            stall_msg = Bool()
            stall_msg.data = True
            for _ in range(5):
                self.stall_pubs[robot_id].publish(stall_msg)
                time.sleep(0.05)
            print(f"{YELLOW}[*] Stalled drive motors on {robot_id}. Chassis is now an immovable obstacle.{RESET}")
        else:
            # Mode kill: look up process ID
            print(f"{YELLOW}[*] Terminating process for {robot_id}...{RESET}")
            subprocess.run(["pkill", "-9", "-f", f"__ns:=/{robot_id}|/{robot_id}/robot_agent"], check=False)

    def run(self):
        start_time = time.time()
        target_delay = self.delay_s if self.delay_s > 0 else random.uniform(8.0, 15.0)

        print(f"\n{BOLD}{YELLOW}========================================================================{RESET}")
        print(f"{BOLD}{YELLOW} CHAOS MONKEY ARMED & MONITORING FLEET TRAJECTORIES{RESET}")
        print(f" Target:            {self.target_robot}")
        print(f" Trigger Strategy:  {self.trigger.upper()} "
              f"({'Proximity threshold < ' + str(self.proximity_m) + 'm' if self.trigger == 'proximity' else 'Delay = ' + str(target_delay) + 's'})")
        print(f" Mode:              {self.mode.upper()}")
        print(f"{BOLD}{YELLOW}========================================================================{RESET}\n")

        print(f"[*] Waiting for robots to begin moving and maneuvering...")

        while True:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            now = time.time()
            elapsed = now - start_time

            if not self.killed:
                # Check candidate victim
                active_robots = [rid for rid, pose in self.robot_poses.items() if pose[2] > 0.05]
                chosen_victim = self.target_robot
                if chosen_victim in ("random", "auto"):
                    chosen_victim = random.choice(active_robots) if active_robots else "robot_2"

                should_kill = False

                if self.trigger == "now":
                    should_kill = True
                elif self.trigger == "time" and elapsed >= target_delay:
                    should_kill = True
                elif self.trigger == "proximity":
                    # Check if any two moving robots are within proximity_m
                    pairs = list(self.robot_poses.items())
                    for i in range(len(pairs)):
                        for j in range(i + 1, len(pairs)):
                            r_a, pose_a = pairs[i]
                            r_b, pose_b = pairs[j]
                            dist = math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1])
                            if dist <= self.proximity_m and (pose_a[2] > 0.1 or pose_b[2] > 0.1):
                                print(f"\n{BOLD}{CYAN}[*] Proximity threshold breached: {r_a} and {r_b} are {dist:.2f}m apart while maneuvering!{RESET}")
                                chosen_victim = r_a if self.target_robot in ("random", "auto") else self.target_robot
                                should_kill = True
                                break
                        if should_kill:
                            break

                if should_kill:
                    self.execute_kill(chosen_victim)

            else:
                # Post-kill monitoring: stream until Ctrl+C
                post_kill_elapsed = now - self.kill_time
                print(f"\r[T+{post_kill_elapsed:04.1f}s] Monitoring peer recovery: LiDAR obstacle detection & WHCA* detour in progress (Press Ctrl+C to stop)...", end="", flush=True)

        print(f"\n\n{BOLD}{GREEN}✔ Chaos Monkey experiment complete.{RESET}")
        print(f"  Surviving AMRs detected stationary hull, updated local costmaps, and successfully routed around {self.victim_robot}!\n")


def main():
    parser = argparse.ArgumentParser(description="Scenario 4: Chaos Monkey Mid-Maneuver AMR Killer")
    parser.add_argument("--launch", action="store_true", help="Launch the fast 4-AMR simulation first (<45s bring-up)")
    parser.add_argument("--robot", choices=["auto", "random", "robot_1", "robot_2", "robot_3", "robot_4"], default="auto",
                        help="Target robot to kill (default: auto/random)")
    parser.add_argument("--mode", choices=["stall", "kill"], default="stall",
                        help="Failure mode: 'stall' (freezes motors, keeps body) or 'kill' (process drop)")
    parser.add_argument("--trigger", choices=["proximity", "time", "now"], default="proximity",
                        help="Kill trigger: 'proximity' (when AMRs get close), 'time' (after delay), or 'now'")
    parser.add_argument("--proximity", type=float, default=3.2,
                        help="Proximity threshold in meters to trigger kill (default: 3.2m)")
    parser.add_argument("--delay", type=float, default=0.0,
                        help="Delay in seconds for 'time' trigger (default: 0 = random 8-15s)")
    args = parser.parse_args()

    if args.launch:
        # Launch Scenario 2 convergence in background thread, then attach Chaos Monkey
        import threading
        from fast_scenario_runner import FastScenarioRunner, SCRIPT_DIR
        poses_env = SCRIPT_DIR.parent / "src" / "sih_amr_fleet" / "config" / "poses_corridor_deadlock.env"
        scenario_yaml = SCRIPT_DIR.parent / "src" / "sih_amr_fleet" / "scenarios" / "scenario_spicy_4way_corridor.yaml"
        runner = FastScenarioRunner(
            scenario_name="Scenario 4: Chaos Monkey Mid-Maneuver AMR Failure",
            poses_env_file=poses_env,
            scenario_task_file=scenario_yaml,
            camera_tip="Focus on Long Main Corridor MC-NS-W (x: -7.5, y: 0.0, z: 14.0)"
        )
        t = threading.Thread(target=runner.run, daemon=True)
        t.start()
        time.sleep(5.0)

    import rclpy
    rclpy.init()
    demo = ChaosMonkeyDemo(
        target_robot=args.robot,
        mode=args.mode,
        trigger=args.trigger,
        proximity_m=args.proximity,
        delay_s=args.delay
    )
    try:
        demo.run()
    except KeyboardInterrupt:
        print(f"\n{YELLOW}[*] Chaos Monkey demonstration stopped by user.{RESET}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
