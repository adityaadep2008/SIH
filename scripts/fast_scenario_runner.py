#!/usr/bin/env python3
"""Fast Scenario Runner Engine for SIH Multi-AMR Fleet Edge-Case Demonstrations.

Features:
- Fast bringup (< 45s) using kinematic LiDAR carrier backend & consolidated nodes
- Pauses Gazebo simulation clock once all 4 AMRs are verified at spawn poses
- Injects scenario tasks while clock is frozen
- Unpauses clock on dramatic countdown (3.. 2.. 1.. GO!)
- Streams real-time algorithmic deliberations (ORCA, Co-WHCA*, Corridor Mutex, CBBA)
  until human presses Ctrl+C
"""

import math
import os
import queue
import re
import signal
import subprocess
import sys
import datetime
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
SIH_ROOT = SCRIPT_DIR.parent
WORKSPACE = SIH_ROOT.parent.parent

# Guarantee unified Cyclone DDS middleware across all ROS 2 nodes and scripts
os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
os.environ.setdefault("ROS_DOMAIN_ID", "42")
os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

# ANSI Colors
BOLD = "\033[1m"
RESET = "\033[0m"
GREEN = "\033[92m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
RED = "\033[91m"
MAGENTA = "\033[95m"
DIM = "\033[2m"
BG_BLUE = "\033[44m"
WHITE = "\033[37m"

# Regex for algorithmic deliberation logs in fleet.log
RE_ORCA = re.compile(r"\[(?P<robot>robot_\d):ORCA\]\s*(?P<msg>.*)")
RE_WHCA = re.compile(r"\[(?P<robot>robot_\d):WHCA\*?\]\s*(?P<msg>.*)")
RE_MUTEX = re.compile(r"\[(?P<robot>robot_\d):(?:CorridorMutex|MUTEX)\]\s*(?P<msg>.*)")
RE_BLOCKAGE = re.compile(r"\[(?P<robot>robot_\d):BlockageDetector\]\s*(?P<msg>.*)")
RE_CBBA = re.compile(r"\[(?P<robot>robot_\d):CBBA\]\s*(?P<msg>.*)")
RE_EXECUTOR = re.compile(r"\[(?P<robot>robot_\d):TaskExecutor\]\s*(?P<msg>.*)")


def clean_lingering_processes():
    """Ensure clean slate before starting a scenario."""
    patterns = [
        "gz sim", "gz-sim", "ros_gz_bridge", "parameter_bridge",
        "robot_agent_process", "data_collection_node", "obstacle_spawner_node",
        "warehouse_map_node", "random_task_generator_node", "spawn_carrier_amr",
        "spawn_minimal_amr", "twist_stamper", "localization_node",
        "interface_readiness", "robot_state_publisher", "kinematic_carrier_node",
        "dashboard_bridge_node", "whca_planner_node", "cbba_node"
    ]
    pkill_cmd = f"pkill -15 -f '({'|'.join(patterns)})'"
    subprocess.run(["bash", "-c", pkill_cmd], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.8)
    pkill_9 = f"pkill -9 -f '({'|'.join(patterns)})'"
    subprocess.run(["bash", "-c", pkill_9], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    subprocess.run(["ros2", "daemon", "stop"], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["ros2", "daemon", "start"], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    trigger = Path("/tmp/sih_scenario_trigger")
    if trigger.exists():
        try:
            trigger.unlink()
        except OSError:
            pass


class FastScenarioRunner:
    def __init__(
        self,
        scenario_name: str,
        poses_env_file: Path,
        scenario_task_file: Path,
        camera_tip: str,
        speed_mps: float = 0.30,
        **kwargs
    ):
        self.scenario_name = scenario_name
        self.poses_env_file = poses_env_file
        self.scenario_task_file = scenario_task_file
        self.camera_tip = camera_tip
        self.speed_mps = speed_mps
        
        self.run_id = f"demo_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}"
        self.log_dir = WORKSPACE / "log" / "edge_case_runs" / self.run_id
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.fleet_log_file = self.log_dir / "fleet.log"
        
        self.process: Optional[subprocess.Popen] = None
        self.shutting_down = False
        self.robot_states: Dict[str, Tuple[float, float, float]] = {}  # id -> (x, y, speed)
        self.min_clearance = float("inf")
        self.min_pair = ("R1", "R2")

    def shutdown(self, signum=None, frame=None):
        if self.shutting_down:
            return
        self.shutting_down = True
        print(f"\n\n{YELLOW}[*] Stopping scenario and cleaning up fleet processes...{RESET}")
        if self.process and self.process.poll() is None:
            try:
                os.killpg(os.getpgid(self.process.pid), signal.SIGINT)
                time.sleep(1.0)
                if self.process.poll() is None:
                    os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)
            except Exception:
                pass
        clean_lingering_processes()
        print(f"{GREEN}✔ Demonstration cleanly terminated.{RESET}\n")
        sys.exit(0)

    def run(self):
        signal.signal(signal.SIGINT, self.shutdown)
        signal.signal(signal.SIGTERM, self.shutdown)

        print(f"\n{BOLD}{BG_BLUE}{WHITE} ======================================================================== {RESET}")
        print(f"{BOLD}{BG_BLUE}{WHITE}  EDGE CASE DEMONSTRATION: {self.scenario_name.upper()} {RESET}")
        print(f"{BOLD}{BG_BLUE}{WHITE} ======================================================================== {RESET}")
        print(f" • Fast Spawner:     Kinematic LiDAR Carrier Backend (< 45s)")
        print(f" • Poses Profile:    {self.poses_env_file.name}")
        print(f" • Scenario Tasks:   {self.scenario_task_file.name}")
        print(f" • Gazebo Tip:       {BOLD}{self.camera_tip}{RESET}\n")

        print(f"{YELLOW}[*] Preparing clean environment...{RESET}")
        clean_lingering_processes()

        env = os.environ.copy()
        env["SIH_AMR_POSES_FILE"] = str(self.poses_env_file)
        env["FLEET_COUNT"] = "4"
        env["SIMULATION_BACKEND"] = "kinematic_lidar_carrier"
        env["SETTLE_SECONDS"] = "1"
        env["START_GUI"] = "true"
        env["START_FLEET"] = "true"
        env["FLEET_RANDOM_TASKS"] = "false"
        env["FLEET_SCENARIO_FILE"] = str(self.scenario_task_file)
        env["FLEET_RECORD_DATA"] = "false"
        env["FLEET_TRACKING_SPEED_MPS"] = str(self.speed_mps)
        env["LOG_DIR"] = str(self.log_dir)
        env["RENDER_ENGINE"] = "ogre2"
        env["GUI_RENDER_ENGINE"] = "ogre2"

        # Check Cyclone DDS
        env["SIH_RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        env["ROS_DOMAIN_ID"] = "42"
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

        launch_script = SIH_ROOT / "scripts" / "launch_fleet_amrs.sh"
        print(f"{CYAN}[*] Starting Gazebo GUI and bringing up 4 AMRs at conflict coordinates...{RESET}")
        start_bringup = time.time()

        self.process = subprocess.Popen(
            ["bash", str(launch_script)],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
            text=True,
            bufsize=1
        )

        output_queue = queue.Queue()
        def reader():
            try:
                for line in iter(self.process.stdout.readline, ''):
                    output_queue.put(line)
                self.process.stdout.close()
            except Exception:
                pass

        t = threading.Thread(target=reader, daemon=True)
        t.start()

        # Step 1: Wait for AMRs to pass bring-up
        bringup_done = False
        while self.process.poll() is None:
            while not output_queue.empty():
                line = output_queue.get_nowait()
                if "Starting robot_" in line:
                    m = re.search(r"Starting (robot_\d) at x=([-\d.]+) y=([-\d.]+) yaw=([-\d.]+)", line)
                    if m:
                        print(f"  {CYAN}⚡ Spawning {m.group(1)}{RESET} at ({m.group(2)}, {m.group(3)}, yaw={m.group(4)})")
                elif "passed all gates" in line:
                    m = re.search(r"(robot_\d) passed all gates", line)
                    if m:
                        print(f"  {GREEN}✔ {m.group(1)} verified in Gazebo!{RESET}")
                elif "All 4 AMRs passed bring-up" in line or "fleet_launch_started" in line:
                    bringup_done = True
                    break
                elif "ERROR:" in line or "fail" in line or "[GAZEBO POSE" in line or "MISMATCH" in line or "TIMEOUT" in line:
                    print(f"  {RED}{line.strip()}{RESET}")

            if bringup_done:
                break
            time.sleep(0.1)

        # Drain any remaining lines from the launcher
        while not output_queue.empty():
            line = output_queue.get_nowait()
            if "passed all gates" in line:
                m = re.search(r"(robot_\d) passed all gates", line)
                if m:
                    print(f"  {GREEN}✔ {m.group(1)} verified in Gazebo!{RESET}")
            elif "All 4 AMRs passed bring-up" in line or "fleet_launch_started" in line:
                bringup_done = True
            elif "ERROR:" in line or "fail" in line or "[GAZEBO POSE" in line or "MISMATCH" in line or "TIMEOUT" in line:
                print(f"  {RED}{line.strip()}{RESET}")

        if not bringup_done or self.process.poll() is not None:
            exit_code = self.process.poll()
            print(f"\n{BOLD}{RED}❌ Fleet bring-up failed (exit code: {exit_code})! Aborting scenario.{RESET}")
            self.shutdown()
            sys.exit(1)

        bringup_dur = time.time() - start_bringup
        print(f"\n{BOLD}{GREEN}✔ All 4 AMRs brought up & verified in Gazebo in {bringup_dur:.1f}s!{RESET}\n")

        # Step 2: Live Deliberation Streaming Loop (Runs until Ctrl+C)
        print(f"{BOLD}{MAGENTA}========================================================================{RESET}")
        print(f"{BOLD}{MAGENTA} LIVE MULTI-AMR DELIBERATION STREAM (Press Ctrl+C to stop demo) {RESET}")
        print(f"{BOLD}{MAGENTA}========================================================================{RESET}\n")

        fleet_log_fd = None
        start_sim = time.time()
        last_stat_time = 0.0

        try:
            while self.process.poll() is None:
                # Tail fleet.log for mathematical deliberations
                if fleet_log_fd is None and self.fleet_log_file.exists():
                    fleet_log_fd = open(self.fleet_log_file, "r", encoding="utf-8", errors="ignore")

                if fleet_log_fd is not None:
                    for line in fleet_log_fd:
                        # ORCA
                        m = RE_ORCA.search(line)
                        if m:
                            print(f"{GREEN}[ORCA:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue
                        # WHCA*
                        m = RE_WHCA.search(line)
                        if m:
                            print(f"{CYAN}[WHCA*:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue
                        # Mutex
                        m = RE_MUTEX.search(line)
                        if m:
                            print(f"{MAGENTA}[MUTEX:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue
                        # Blockage
                        m = RE_BLOCKAGE.search(line)
                        if m:
                            print(f"{RED}[BLOCKAGE:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue
                        # CBBA
                        m = RE_CBBA.search(line)
                        if m:
                            print(f"{YELLOW}[CBBA:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue
                        # Task Executor
                        m = RE_EXECUTOR.search(line)
                        if m:
                            print(f"{WHITE}[EXEC:{m.group('robot')}]{RESET} {m.group('msg').strip()}")
                            continue

                # Also drain launcher output
                while not output_queue.empty():
                    _ = output_queue.get_nowait()

                time.sleep(0.05)

        except KeyboardInterrupt:
            self.shutdown()
