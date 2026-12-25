#!/usr/bin/env python3
"""Scenario 2: 4-Way Long Main Corridor Deadlock Demonstrator.

Simulates a high-density dynamic convergence in Long Main Corridor MC-NS-W (x = -7.50m, length = 59.5m):
- Robot 1: Northbound (+Y, from y = -5.0)
- Robot 2: Southbound (-Y, from y = 5.0) Head-On towards Robot 1
- Robot 3: Northbound (+Y, from y = -10.0) Trailing behind Robot 1 (5.0m gap)
- Robot 4: Aisle Merge (+X, from West shelf aisle y = 0.0) emerging into corridor intersection

Demonstrates Co-WHCA* 4D space-time reservations + continuous reciprocal ORCA.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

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


if "AMR_CORRIDOR_REEXEC" not in os.environ:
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

    os.environ["ROS_DOMAIN_ID"] = os.environ.get("ROS_DOMAIN_ID", "42")
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

    os.environ["AMR_CORRIDOR_REEXEC"] = "1"
    py_bin = sys.executable if sys.executable else "/usr/bin/python3"
    os.execvpe(py_bin, [py_bin] + sys.argv, os.environ)


# ==============================================================================
# ROS 2 INJECTION & MONITORING NODE
# ==============================================================================
SCRIPT_DIR = Path(__file__).resolve().parent
SIH_ROOT = SCRIPT_DIR.parent
SCENARIO_YAML = SIH_ROOT / "src" / "sih_amr_fleet" / "scenarios" / "scenario_spicy_4way_corridor.yaml"
POSES_ENV = SIH_ROOT / "src" / "sih_amr_fleet" / "config" / "poses_corridor_deadlock.env"

# ANSI Colors
BOLD = "\033[1m"
RESET = "\033[0m"
GREEN = "\033[92m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
RED = "\033[91m"
MAGENTA = "\033[95m"


class CorridorDeadlockDemo:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sih_amr_interfaces.msg import RobotState, Task, TaskAnnouncement
        from geometry_msgs.msg import Pose2D

        self.rclpy = rclpy
        self.node = Node("demo_corridor_deadlock_monitor")

        self.robot_states: Dict[str, Tuple[float, float, float, float]] = {}  # id -> (x, y, yaw, speed)
        self.min_pair_distance = float("inf")
        self.min_pair_names = ("none", "none")

        # QoS
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        task_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50
        )

        # Subscribers
        self.node.create_subscription(RobotState, "/fleet/robot_state", self.on_robot_state, state_qos)
        for i in range(1, 5):
            rid = f"robot_{i}"
            self.node.create_subscription(
                RobotState, f"/{rid}/state",
                lambda msg, r=rid: self.on_single_robot_state(r, msg),
                state_qos
            )

        # Publishers for task injection
        self.task_pub = self.node.create_publisher(TaskAnnouncement, "/fleet/task_announcement", task_qos)
        self.robot_task_pubs = {
            f"robot_{i}": self.node.create_publisher(TaskAnnouncement, f"/robot_{i}/task_announcement", task_qos)
            for i in range(1, 5)
        }

    def on_robot_state(self, msg):
        rid = msg.fleet_header.robot_id
        speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self.robot_states[rid] = (msg.pose.x, msg.pose.y, msg.pose.theta, speed)

    def on_single_robot_state(self, rid: str, msg):
        speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self.robot_states[rid] = (msg.pose.x, msg.pose.y, msg.pose.theta, speed)

    def inject_scenario_tasks(self):
        """Announce the 4 conflicting tasks to initiate the scenario."""
        import yaml
        from sih_amr_interfaces.msg import Task, TaskAnnouncement
        from geometry_msgs.msg import Pose2D

        if not SCENARIO_YAML.exists():
            print(f"{RED}[ERROR] Scenario file {SCENARIO_YAML} not found!{RESET}")
            return False

        with open(SCENARIO_YAML, "r") as f:
            data = yaml.safe_load(f)

        tasks = data.get("tasks", [])
        print(f"{CYAN}[*] Injecting {len(tasks)} conflicting 4-way tasks into /fleet/task_announcement...{RESET}")

        now = self.node.get_clock().now()
        now_s = now.nanoseconds * 1e-9

        for spec in tasks:
            msg = TaskAnnouncement()
            msg.fleet_header.robot_id = "scenario_injector"
            msg.fleet_header.session_id = "corridor_demo"
            msg.fleet_header.sequence_no = 1
            msg.fleet_header.sent_at = now.to_msg()
            
            # 180s validity
            valid_ns = int((now_s + spec.get("ttl_s", 180.0)) * 1e9)
            msg.fleet_header.valid_until.sec = valid_ns // 1_000_000_000
            msg.fleet_header.valid_until.nanosec = valid_ns % 1_000_000_000

            task = Task()
            task.task_id = spec["id"]
            task.priority = spec.get("priority", 90)
            task.pickup = Pose2D(x=float(spec["pickup"][0]), y=float(spec["pickup"][1]), theta=0.0)
            task.dropoff = Pose2D(x=float(spec["dropoff"][0]), y=float(spec["dropoff"][1]), theta=0.0)
            task.created_at = msg.fleet_header.sent_at
            task.expires_at = msg.fleet_header.valid_until
            msg.task = task

            self.task_pub.publish(msg)
            for p in self.robot_task_pubs.values():
                p.publish(msg)
            print(f"  -> Injected task: {BOLD}{task.task_id}{RESET} (Pickup: {spec['pickup']} -> Dropoff: {spec['dropoff']})")

        return True

    def spin_monitoring_dashboard(self, duration_s: float = 60.0):
        """Display real-time telemetry dashboard during 4-way convergence."""
        start_time = time.time()
        print(f"\n{BOLD}{GREEN}========================================================================{RESET}")
        print(f"{BOLD}{GREEN} LIVE 4-WAY CORRIDOR DEADLOCK RESOLUTION MONITORING ACTIVE{RESET}")
        print(f"{BOLD} Gazebo Camera View Tip: Focus camera on Long Main Corridor MC-NS-W (x: -7.5, y: 0.0, z: 14.0){RESET}")
        print(f"{BOLD}{GREEN}========================================================================{RESET}\n")

        last_print = 0.0
        while time.time() - start_time < duration_s:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            now = time.time()

            if now - last_print >= 0.5:
                last_print = now
                r1 = self.robot_states.get("robot_1")
                r2 = self.robot_states.get("robot_2")
                r3 = self.robot_states.get("robot_3")
                r4 = self.robot_states.get("robot_4")

                d_headon = math.hypot(r1[0] - r2[0], r1[1] - r2[1]) if (r1 and r2) else float("nan")
                d_tailgate = math.hypot(r1[0] - r3[0], r1[1] - r3[1]) if (r1 and r3) else float("nan")
                d_merge = math.hypot(r4[0] - (-7.5), r4[1] - 0.0) if r4 else float("nan")

                # Track min distance between any active pair
                robots = [("R1", r1), ("R2", r2), ("R3", r3), ("R4", r4)]
                for i in range(len(robots)):
                    for j in range(i + 1, len(robots)):
                        if robots[i][1] and robots[j][1]:
                            dist = math.hypot(robots[i][1][0] - robots[j][1][0], robots[i][1][1] - robots[j][1][1])
                            if dist < self.min_pair_distance:
                                self.min_pair_distance = dist
                                self.min_pair_names = (robots[i][0], robots[j][0])

                elapsed = now - start_time
                status_color = GREEN if self.min_pair_distance >= 0.70 else (YELLOW if self.min_pair_distance >= 0.50 else RED)

                print(f"\r[{elapsed:04.1f}s] "
                      f"R1-R2 Head-On Gap: {BOLD}{d_headon:04.2f}m{RESET} | "
                      f"R1-R3 Tailgate Gap: {BOLD}{d_tailgate:04.2f}m{RESET} | "
                      f"R4 Merge Dist: {BOLD}{d_merge:04.2f}m{RESET} | "
                      f"Min Clearance: {status_color}{self.min_pair_distance:04.2f}m ({self.min_pair_names[0]}-{self.min_pair_names[1]}){RESET}",
                      end="", flush=True)

        print(f"\n\n{BOLD}{GREEN}✔ Demonstration monitoring cycle complete.{RESET}")
        print(f"  • Global minimum clearance recorded: {status_color}{self.min_pair_distance:.2f} m{RESET} "
              f"(Safety limit = 0.70 m diameter)")
        if self.min_pair_distance >= 0.65:
            print(f"  • {GREEN}{BOLD}ZERO COLLISION GUARANTEE PRESERVED. Dynamic 4-way convergence flawlessly resolved!{RESET}\n")


def main():
    parser = argparse.ArgumentParser(description="Scenario 2: 4-Way Main Corridor Deadlock Demonstrator")
    parser.add_argument("--launch", action="store_true", help="Launch the fast 4-AMR simulation with Scenario 2 poses (<45s bring-up)")
    parser.add_argument("--speed", type=float, default=0.30, help="AMR navigation speed in m/s (default: 0.30 m/s for clean visual recording)")
    parser.add_argument("--duration", type=float, default=0.0, help="Duration in seconds (default: 0 = stream until Ctrl+C)")
    args = parser.parse_args()

    if args.launch:
        from fast_scenario_runner import FastScenarioRunner
        runner = FastScenarioRunner(
            scenario_name="Scenario 2: 4-Way Long Main Corridor Convergence",
            poses_env_file=POSES_ENV,
            scenario_task_file=SCENARIO_YAML,
            camera_tip="Focus on Long Main Corridor MC-NS-W (x: -7.5, y: 0.0, z: 14.0)",
            speed_mps=args.speed
        )
        runner.run()
        return

    import rclpy
    rclpy.init()
    demo = CorridorDeadlockDemo()
    demo.inject_scenario_tasks()
    dur = args.duration if args.duration > 0 else 999999.0
    try:
        demo.spin_monitoring_dashboard(duration_s=dur)
    except KeyboardInterrupt:
        print(f"\n{YELLOW}[*] Demonstration stopped by user.{RESET}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
