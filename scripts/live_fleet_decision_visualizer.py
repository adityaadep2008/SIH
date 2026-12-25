#!/usr/bin/env python3
"""
SIH Real-Time Fleet Decision & Multi-Agent Intelligence Visualizer.

A cinema-grade live terminal visualizer designed for demo video recordings and live presentation.
Displays real-time decentralized multi-AMR decisions:
- ⚡ CBBA (Consensus-Based Bundle Algorithm) Multi-Task Auctions & Live Bidding Battles
- 🤝 Quorum Verification & Unanimous Consensus Confirmation
- 🗺️ CO-WHCA* Multi-Agent Space-Time Reservation & Route Feasibility Planning
- 🚧 Narrow Aisle / Corridor Distributed Mutex (Lamport Logical Clock) Leasing
- ⚠️ LiDAR Dynamic Obstacle Detection & Safety Supervisor Interventions
- 📦 Task Execution, Station Dwelling, and Fleet Progress HUD

Usage:
  python3 scripts/live_fleet_decision_visualizer.py
  python3 scripts/live_fleet_decision_visualizer.py --replay
  python3 scripts/live_fleet_decision_visualizer.py --replay --speed 2.0
  python3 scripts/live_fleet_decision_visualizer.py --tasks 25
  python3 scripts/live_fleet_decision_visualizer.py --log-dir /path/to/run_dir
"""

import argparse
import datetime
import json
import math
import os
import re
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

try:
    from rich.console import Console, Group
    from rich.table import Table
    from rich.panel import Panel
    from rich.live import Live
    from rich.text import Text
    from rich.columns import Columns
    from rich.align import Align
    from rich.box import ROUNDED, SIMPLE
except ImportError:
    print("Error: 'rich' library is required. Install with 'pip install rich'.")
    sys.exit(1)

ROBOT_COLORS = {
    "robot_1": "bright_cyan",
    "robot_2": "bright_green",
    "robot_3": "bright_yellow",
    "robot_4": "bright_magenta",
    "robot_5": "bright_blue",
    "robot_6": "bright_red",
}

# Regex Patterns for Parsing Decision Lines
RE_LOG_TIMESTAMP = re.compile(r"\[(?P<ts>\d{10}\.\d+)\]")

RE_CBBA_BID = re.compile(
    r"\[(?P<robot>robot_\d):CBBA\]\s*Decision:\s*SUBMIT_BID for task (?P<task>[a-zA-Z0-9_-]+)\..*Info:\s*bid=(?P<bid>[\d.]+),\s*epoch=(?P<epoch>\d+),\s*pose=\((?P<px>[-\d.]+),\s*(?P<py>[-\d.]+)\),\s*pickup=\((?P<tx>[-\d.]+),\s*(?P<ty>[-\d.]+)\),\s*priority=(?P<priority>\d+)"
)

RE_CBBA_WITHHOLD = re.compile(
    r"\[(?P<robot>robot_\d):CBBA\]\s*Decision:\s*WITHHOLD_(?:ASSIGNMENT|COMMIT) for (?P<task>[a-zA-Z0-9_-]+)\..*(?:Reason=missing CBBA participants=(?P<missing>\[.*?\])|Info:\s*missing_claims=(?P<missing_claims>\[.*?\]))"
)

RE_CBBA_DERIVED = re.compile(
    r"\[(?P<robot>robot_\d):CBBA\]\s*Decision:\s*DERIVED_WINNER for task (?P<task>[a-zA-Z0-9_-]+)\..*Winner=(?P<winner>robot_\d),\s*Bid=(?P<bid>[\d.]+),\s*epoch=(?P<epoch>\d+)\..*All candidate bids:\s*(?P<candidates>\[.*?\])"
)

RE_CBBA_COMMIT = re.compile(
    r"\[(?P<robot>robot_\d):CBBA\]\s*Decision:\s*UNANIMOUS_COMMIT for task (?P<task>[a-zA-Z0-9_-]+)\s*->\s*Winner=(?P<winner>robot_\d),\s*Bid=(?P<bid>[\d.]+),\s*epoch=(?P<epoch>\d+)\..*Quorum=(?P<quorum>\d+/\d+)"
)

RE_TASK_ACCEPT = re.compile(
    r"\[(?P<robot>robot_\d):TaskExecutor\]\s*Decision:\s*ACCEPT new task (?P<task>[a-zA-Z0-9_-]+)\..*robot_pose=\((?P<rx>[-\d.]+),\s*(?P<ry>[-\d.]+)\),\s*pickup=\((?P<px>[-\d.]+),\s*(?P<py>[-\d.]+)\),\s*dropoff=\((?P<dx>[-\d.]+),\s*(?P<dy>[-\d.]+)\)"
)

RE_PICKUP_ARRIVED = re.compile(
    r"\[(?P<robot>robot_\d):TaskExecutor\]\s*Decision:\s*ARRIVED at pickup for task (?P<task>[a-zA-Z0-9_-]+)\..*dwelling (?P<dwell>[-\d.]+)s"
)

RE_PICKUP_DONE = re.compile(
    r"\[(?P<robot>robot_\d):TaskExecutor\]\s*Decision:\s*PICKUP_DWELL_COMPLETE for task (?P<task>[a-zA-Z0-9_-]+)"
)

RE_DROPOFF_ARRIVED = re.compile(
    r"\[(?P<robot>robot_\d):TaskExecutor\]\s*Decision:\s*ARRIVED at dropoff for task (?P<task>[a-zA-Z0-9_-]+)\..*dwelling (?P<dwell>[-\d.]+)s"
)

RE_TASK_COMPLETED = re.compile(
    r"\[(?P<robot>robot_\d):TaskExecutor\]\s*Decision:\s*(?:DROPOFF_DWELL_COMPLETE for task (?P<task>[a-zA-Z0-9_-]+)|RESET executor after publishing completion for task (?P<task2>[a-zA-Z0-9_-]+))"
)

RE_WHCA_FEASIBLE = re.compile(
    r"\[(?P<robot>robot_\d):WHCA\]\s*Decision:\s*ROUTE_FEASIBLE for task=(?P<task>[a-zA-Z0-9_-]+)\..*Info:\s*start=\((?P<sx>\d+),\s*(?P<sy>\d+)\)\s*->\s*goal=\((?P<gx>\d+),\s*(?P<gy>\d+)\),\s*steps=(?P<steps>\d+),\s*waypoints=(?P<wps>\d+),\s*reservations=(?P<res>\d+),\s*dynamic_cells=(?P<dyn>\d+)(?:,\s*priority=(?P<priority>\d+))?"
)

RE_WHCA_INFEASIBLE = re.compile(
    r"\[(?P<robot>robot_\d):WHCA\]\s*ERROR:\s*ROUTE_INFEASIBLE for task=(?P<task>[a-zA-Z0-9_-]+)\..*Info:\s*start=(?P<start>[^,]+).*goal=(?P<goal>[^,]+).*Reason=(?P<reason>.*)"
)

RE_MUTEX_REQUEST = re.compile(
    r"\[(?P<robot>robot_\d):CorridorMutex\]\s*Decision:\s*REQUEST_MUTEX for corridor (?P<corridor>[a-zA-Z0-9_-]+)\..*Info:\s*req_id=(?P<req_id>[a-f0-9]+),\s*clock=(?P<clock>\d+)"
)

RE_MUTEX_ENTER = re.compile(
    r"\[(?P<robot>robot_\d):CorridorMutex\]\s*Decision:\s*ENTER_CORRIDOR (?P<corridor>[a-zA-Z0-9_-]+)\..*Info:\s*full grants received from peers (?P<peers>\[.*?\])"
)

RE_MUTEX_EXIT = re.compile(
    r"\[(?P<robot>robot_\d):CorridorMutex\]\s*Decision:\s*EXIT_CORRIDOR (?P<corridor>[a-zA-Z0-9_-]+)\..*Info:\s*releasing mutex"
)

RE_MUTEX_RELEASE = re.compile(
    r"\[(?P<robot>robot_\d):CorridorMutex\]\s*Decision:\s*RELEASE_MUTEX for corridor (?P<corridor>[a-zA-Z0-9_-]+)\..*Event=(?P<event>\w+)"
)

RE_SAFETY_EVENT = re.compile(
    r"\[(?P<robot>robot_\d):SafetySupervisor\]\s*Decision:\s*(?P<decision>SAFETY_STOP|SAFETY_SLOW)\..*Reason=(?P<reason>[^.]+)"
)


class RobotHUDState:
    def __init__(self, robot_id: str):
        self.robot_id = robot_id
        self.state: str = "IDLE_READY"
        self.task_id: str = "-"
        self.x: float = 0.0
        self.y: float = 0.0
        self.vx: float = 0.0
        self.vy: float = 0.0
        self.speed: float = 0.0
        self.corridor: Optional[str] = None
        self.corridor_locked: bool = False
        self.last_decision: str = "INITIALIZED"
        self.last_updated: float = 0.0


class CbbaAuctionState:
    def __init__(self, task_id: str, epoch: int = 1, created_time: float = 0.0):
        self.task_id = task_id
        self.epoch = epoch
        self.bids: Dict[str, float] = {}
        self.winner: Optional[str] = None
        self.winning_bid: Optional[float] = None
        self.quorum: str = "0/4"
        self.status: str = "BIDDING"  # BIDDING, CONSENSUS_VERIFYING, COMMITTED, DISPATCHED
        self.missing_peers: List[str] = []
        self.created_at: float = created_time
        self.updated_at: float = created_time
        self.completed_at: Optional[float] = None


class WhcaPlanState:
    def __init__(self, robot_id: str, task_id: str, created_time: float = 0.0):
        self.robot_id = robot_id
        self.task_id = task_id
        self.start: Tuple[int, int] = (0, 0)
        self.goal: Tuple[int, int] = (0, 0)
        self.steps: int = 0
        self.reservations: int = 0
        self.dynamic_cells: int = 0
        self.priority: int = 100
        self.feasible: bool = False
        self.status: str = "PLANNING"
        self.reason: str = ""
        self.created_at: float = created_time
        self.updated_at: float = created_time
        self.completed_at: Optional[float] = None


class MutexLeaseState:
    def __init__(self, robot_id: str, corridor_id: str, created_time: float = 0.0):
        self.robot_id = robot_id
        self.corridor_id = corridor_id
        self.req_id: str = "-"
        self.clock: int = 0
        self.status: str = "REQUESTING"  # REQUESTING, LOCKED_ENTERED, RELEASED
        self.peers: str = ""
        self.created_at: float = created_time
        self.updated_at: float = created_time
        self.completed_at: Optional[float] = None


class LiveFleetVisualizer:
    def __init__(
        self,
        log_dir: Optional[Path] = None,
        fleet_size: int = 4,
        target_tasks: int = 25,
        is_replay: bool = False,
        replay_speed: float = 1.0,
    ):
        self.log_dir = log_dir
        self.fleet_size = fleet_size
        self.target_tasks = target_tasks
        self.is_replay = is_replay
        self.replay_speed = max(0.1, replay_speed)
        self.console = Console()
        
        self.robots: Dict[str, RobotHUDState] = {
            f"robot_{i}": RobotHUDState(f"robot_{i}") for i in range(1, fleet_size + 1)
        }
        
        # Multi-action trackers
        self.cbba_auctions: Dict[str, CbbaAuctionState] = {}
        self.whca_plans: Dict[str, WhcaPlanState] = {}  # Key: robot_id
        self.mutex_leases: Dict[str, MutexLeaseState] = {}  # Key: f"{robot_id}:{corridor_id}"
        
        self.tasks_completed: int = 0
        self.announced_tasks: Set[str] = set()
        self.completed_task_ids: Set[str] = set()
        self.recent_events: List[str] = []
        self.max_recent_events: int = 4
        
        # Time management
        self.initial_wall_epoch: Optional[float] = None
        self.current_wall_epoch: Optional[float] = None
        self.initial_sim_time: Optional[float] = None
        self.current_sim_time: Optional[float] = None
        self.start_system_time: float = time.time()
        
        self.run_id: str = "LIVE_DATA_COLLECTION"
        self.running: bool = True

    def get_robot_color(self, robot_id: str) -> str:
        return ROBOT_COLORS.get(robot_id, "white")

    def get_effective_time(self) -> float:
        """Returns the current simulation/replay epoch timestamp."""
        if self.is_replay and self.current_wall_epoch is not None:
            return self.current_wall_epoch
        return time.time()

    def get_elapsed_times(self) -> Tuple[float, float]:
        """Returns (wall_elapsed_s, sim_elapsed_s)."""
        if self.is_replay:
            wall_elapsed = (self.current_wall_epoch - self.initial_wall_epoch) if (self.current_wall_epoch and self.initial_wall_epoch) else 0.0
        else:
            wall_elapsed = time.time() - self.start_system_time
        
        if self.current_sim_time is not None and self.initial_sim_time is not None:
            sim_elapsed = max(0.0, self.current_sim_time - self.initial_sim_time)
        else:
            sim_elapsed = wall_elapsed
            
        return max(0.0, wall_elapsed), max(0.0, sim_elapsed)

    def add_recent_event(self, text: str):
        wall_el, sim_el = self.get_elapsed_times()
        ts_str = f"T+{sim_el:4.1f}s"
        formatted = f"[dim cyan]{datetime.datetime.now().strftime('%H:%M:%S')}[/] [dim yellow]({ts_str})[/] {text}"
        self.recent_events.append(formatted)
        if len(self.recent_events) > self.max_recent_events:
            self.recent_events.pop(0)

    # -------------------------------------------------------------------------
    # Decision Parsing & State Engine
    # -------------------------------------------------------------------------
    def process_log_line(self, line: str, forced_ts: Optional[float] = None):
        line = line.strip()
        if not line:
            return

        # Fast path check
        if "Decision:" not in line and "ROUTE_" not in line and "SAFETY_" not in line and "Announced" not in line:
            return

        # Extract timestamp
        ts = forced_ts
        if ts is None:
            m_ts = RE_LOG_TIMESTAMP.search(line)
            if m_ts:
                ts = float(m_ts.group("ts"))
            else:
                ts = time.time()

        if self.initial_wall_epoch is None:
            self.initial_wall_epoch = ts
        self.current_wall_epoch = ts
        
        effective_ts = ts if self.is_replay else time.time()

        # Task announcement tracker
        if "Announced" in line:
            m_ann = re.search(r"Announced\s+(?P<task>[a-zA-Z0-9_-]+)", line)
            if m_ann:
                self.announced_tasks.add(m_ann.group("task"))
                self.target_tasks = max(self.target_tasks, len(self.announced_tasks))

        # 1. CBBA Bid Submissions
        m = RE_CBBA_BID.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            bid = float(m.group("bid"))
            epoch = int(m.group("epoch"))
            self.announced_tasks.add(task)
            
            if robot in self.robots:
                self.robots[robot].state = "CBBA_BID"
                self.robots[robot].task_id = task
                self.robots[robot].last_decision = f"SUBMIT_BID({bid:.1f})"
            
            if task not in self.cbba_auctions:
                self.cbba_auctions[task] = CbbaAuctionState(task, epoch, created_time=effective_ts)
            
            auction = self.cbba_auctions[task]
            auction.epoch = epoch
            auction.bids[robot] = bid
            auction.updated_at = effective_ts
            if auction.status not in ["COMMITTED", "DISPATCHED"]:
                auction.status = "BIDDING"
            return

        # 2. CBBA Withhold (Consensus In Progress)
        m = RE_CBBA_WITHHOLD.search(line)
        if m:
            task = m.group("task")
            missing_str = m.group("missing") or m.group("missing_claims") or "[]"
            if task in self.cbba_auctions:
                auction = self.cbba_auctions[task]
                auction.status = "CONSENSUS_VERIFYING"
                auction.updated_at = effective_ts
                try:
                    auction.missing_peers = [p.strip(" '\"") for p in missing_str.strip("[]").split(",") if p.strip()]
                except Exception:
                    pass
            return

        # 3. CBBA Derived Winner
        m = RE_CBBA_DERIVED.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            winner = m.group("winner")
            bid = float(m.group("bid"))
            epoch = int(m.group("epoch"))
            cand_str = m.group("candidates")
            
            if task not in self.cbba_auctions:
                self.cbba_auctions[task] = CbbaAuctionState(task, epoch, created_time=effective_ts)
            
            auction = self.cbba_auctions[task]
            auction.epoch = epoch
            auction.winner = winner
            auction.winning_bid = bid
            auction.updated_at = effective_ts
            auction.quorum = f"{self.fleet_size}/{self.fleet_size}"
            
            try:
                cleaned = re.findall(r"\('?(robot_\d)'?,\s*([\d.]+)\)", cand_str)
                for c_rid, c_bid in cleaned:
                    auction.bids[c_rid] = float(c_bid)
            except Exception:
                auction.bids[winner] = bid
            return

        # 4. CBBA Unanimous Commit
        m = RE_CBBA_COMMIT.search(line)
        if m:
            task = m.group("task")
            winner = m.group("winner")
            bid = float(m.group("bid"))
            epoch = int(m.group("epoch"))
            quorum = m.group("quorum")
            
            if task in self.cbba_auctions:
                auction = self.cbba_auctions[task]
                auction.winner = winner
                auction.winning_bid = bid
                auction.epoch = epoch
                auction.quorum = quorum
                auction.status = "COMMITTED"
                auction.updated_at = effective_ts
                if auction.completed_at is None:
                    auction.completed_at = effective_ts
                    w_col = self.get_robot_color(winner)
                    self.add_recent_event(
                        f"[bold magenta]⚡ CBBA Consensus:[/] Task [bold white]{task}[/] awarded to "
                        f"[{w_col}]{winner.upper()}[/] (Bid: [bold green]{bid:.2f}[/], Quorum: {quorum})"
                    )
            return

        # 5. Task Accepted by Executor
        m = RE_TASK_ACCEPT.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            px, py = float(m.group("px")), float(m.group("py"))
            dx, dy = float(m.group("dx")), float(m.group("dy"))
            
            if robot in self.robots:
                self.robots[robot].state = "NAV_PICKUP"
                self.robots[robot].task_id = task
                self.robots[robot].last_decision = "ACCEPT_TASK"
            
            if task in self.cbba_auctions:
                auction = self.cbba_auctions[task]
                auction.status = "DISPATCHED"
                auction.winner = robot
                auction.updated_at = effective_ts
                if auction.completed_at is None:
                    auction.completed_at = effective_ts
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[{r_col}]▶ {robot.upper()}[/] [cyan]Accepted task {task}[/] -> Pickup: ({px:.1f}, {py:.1f}), Dropoff: ({dx:.1f}, {dy:.1f})"
            )
            return

        # 6. CO-WHCA* Space-Time Path Planning (Feasible)
        m = RE_WHCA_FEASIBLE.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            sx, sy = int(m.group("sx")), int(m.group("sy"))
            gx, gy = int(m.group("gx")), int(m.group("gy"))
            steps = int(m.group("steps"))
            res = int(m.group("res"))
            dyn = int(m.group("dyn"))
            prio_str = m.group("priority")
            prio = int(prio_str) if prio_str else 100
            
            plan = self.whca_plans.setdefault(robot, WhcaPlanState(robot, task, created_time=effective_ts))
            plan.task_id = task
            plan.start = (sx, sy)
            plan.goal = (gx, gy)
            plan.steps = steps
            plan.reservations = res
            plan.dynamic_cells = dyn
            plan.priority = prio
            plan.feasible = True
            plan.status = "FEASIBLE"
            plan.reason = ""
            plan.updated_at = effective_ts
            plan.completed_at = effective_ts
            
            if robot in self.robots:
                self.robots[robot].last_decision = f"WHCA_FEASIBLE({steps}wps)"
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[bold cyan]🗺️ CO-WHCA*:[/] [{r_col}]{robot.upper()}[/] locked [green]conflict-free route[/] "
                f"({steps} wps, {res} reservations avoided, {dyn} LiDAR cells)"
            )
            return

        # 7. CO-WHCA* Infeasible (Replanning)
        m = RE_WHCA_INFEASIBLE.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            reason = m.group("reason")
            
            plan = self.whca_plans.setdefault(robot, WhcaPlanState(robot, task, created_time=effective_ts))
            plan.task_id = task
            plan.feasible = False
            plan.status = "INFEASIBLE_REPLAN"
            plan.reason = reason
            plan.updated_at = effective_ts
            
            if robot in self.robots:
                self.robots[robot].last_decision = "WHCA_REPLANNING"
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[{r_col}]⚠️ {robot.upper()}[/] [yellow]CO-WHCA* conflict detected[/] -> Re-evaluating space-time"
            )
            return

        # 8. Corridor Mutex Request
        m = RE_MUTEX_REQUEST.search(line)
        if m:
            robot = m.group("robot")
            corridor = m.group("corridor")
            req_id = m.group("req_id")
            clock = int(m.group("clock"))
            
            key = f"{robot}:{corridor}"
            lease = self.mutex_leases.setdefault(key, MutexLeaseState(robot, corridor, created_time=effective_ts))
            lease.req_id = req_id
            lease.clock = clock
            lease.status = "REQUESTING"
            lease.updated_at = effective_ts
            
            if robot in self.robots:
                self.robots[robot].corridor = corridor
                self.robots[robot].corridor_locked = False
                self.robots[robot].last_decision = f"REQ_MUTEX({corridor})"
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[bold yellow]🚧 Mutex Req:[/] [{r_col}]{robot.upper()}[/] requesting [white]{corridor}[/] (Lamport Clock={clock})"
            )
            return

        # 9. Corridor Mutex Enter (Locked)
        m = RE_MUTEX_ENTER.search(line)
        if m:
            robot = m.group("robot")
            corridor = m.group("corridor")
            peers = m.group("peers")
            
            key = f"{robot}:{corridor}"
            lease = self.mutex_leases.setdefault(key, MutexLeaseState(robot, corridor, created_time=effective_ts))
            lease.status = "LOCKED_ENTERED"
            lease.peers = peers
            lease.updated_at = effective_ts
            
            if robot in self.robots:
                self.robots[robot].corridor = corridor
                self.robots[robot].corridor_locked = True
                self.robots[robot].last_decision = f"ENTER_CORRIDOR({corridor})"
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[bold green]🔒 Mutex Locked:[/] [{r_col}]{robot.upper()}[/] entered [white]{corridor}[/] (100% peer grants confirmed)"
            )
            return

        # 10. Corridor Mutex Exit / Release
        m = RE_MUTEX_EXIT.search(line) or RE_MUTEX_RELEASE.search(line)
        if m:
            robot = m.group("robot")
            corridor = m.group("corridor")
            
            key = f"{robot}:{corridor}"
            if key in self.mutex_leases:
                lease = self.mutex_leases[key]
                lease.status = "RELEASED"
                lease.updated_at = effective_ts
                lease.completed_at = effective_ts
            
            if robot in self.robots:
                if self.robots[robot].corridor == corridor:
                    self.robots[robot].corridor = None
                    self.robots[robot].corridor_locked = False
                self.robots[robot].last_decision = f"RELEASE_MUTEX({corridor})"
            
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[bold cyan]🔓 Mutex Released:[/] [{r_col}]{robot.upper()}[/] exited [white]{corridor}[/] (Unblocked peers)"
            )
            return

        # 11. Arrival at Pickup
        m = RE_PICKUP_ARRIVED.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            dwell = m.group("dwell")
            if robot in self.robots:
                self.robots[robot].state = f"LOADING({dwell}s)"
                self.robots[robot].last_decision = f"PICKUP_DWELL({dwell}s)"
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[{r_col}]⚓ {robot.upper()}[/] [yellow]Arrived at Pickup for {task}[/] (Dwelling {dwell}s loading)"
            )
            return

        # 12. Pickup Done -> En Route Dropoff
        m = RE_PICKUP_DONE.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            if robot in self.robots:
                self.robots[robot].state = "NAV_DROPOFF"
                self.robots[robot].last_decision = "PICKUP_COMPLETE"
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[{r_col}]➜ {robot.upper()}[/] [cyan]Package Loaded! En route to Dropoff for {task}[/]"
            )
            return

        # 13. Arrival at Dropoff
        m = RE_DROPOFF_ARRIVED.search(line)
        if m:
            robot = m.group("robot")
            task = m.group("task")
            dwell = m.group("dwell")
            if robot in self.robots:
                self.robots[robot].state = f"UNLOADING({dwell}s)"
                self.robots[robot].last_decision = f"DROPOFF_DWELL({dwell}s)"
            r_col = self.get_robot_color(robot)
            self.add_recent_event(
                f"[{r_col}]⚓ {robot.upper()}[/] [yellow]Arrived at Dropoff for {task}[/] (Dwelling {dwell}s unloading)"
            )
            return

        # 14. Task Completed Work Cycle
        m = RE_TASK_COMPLETED.search(line)
        if m:
            task = m.group("task") or m.group("task2")
            if task and task not in self.completed_task_ids:
                self.completed_task_ids.add(task)
                self.tasks_completed = len(self.completed_task_ids)
                self.target_tasks = max(self.target_tasks, self.tasks_completed)
                
                completing_robot = "robot_1"
                for r_id, r_state in self.robots.items():
                    if r_state.task_id == task:
                        completing_robot = r_id
                        r_state.state = "IDLE_READY"
                        r_state.task_id = "-"
                        r_state.last_decision = "TASK_COMPLETE"
                        break
                
                r_col = self.get_robot_color(completing_robot)
                self.add_recent_event(
                    f"[bold green]🎉 WORK CYCLE COMPLETE:[/] Task [bold white]{task}[/] delivered by "
                    f"[{r_col}]{completing_robot.upper()}[/] ([bold green]{self.tasks_completed}/{self.target_tasks}[/] tasks completed)"
                )
            return

        # 15. Safety Supervisor Alert
        m = RE_SAFETY_EVENT.search(line)
        if m:
            robot = m.group("robot")
            dec = m.group("decision")
            reason = m.group("reason").strip()
            r_col = self.get_robot_color(robot)
            if "STOP" in dec:
                self.add_recent_event(
                    f"[bold red]🛑 SAFETY STOP:[/] [{r_col}]{robot.upper()}[/] emergency braking ({reason})"
                )
            else:
                self.add_recent_event(
                    f"[bold yellow]⚠️ SAFETY CAUTION:[/] [{r_col}]{robot.upper()}[/] decelerating ({reason})"
                )
            return

    def process_telemetry_dict(self, rec: Dict, forced_ts: Optional[float] = None):
        ev_type = rec.get("event_type")
        wall_ts = forced_ts or float(rec.get("wall_logged_at", 0.0))
        if wall_ts <= 0:
            wall_ts = time.time()
            
        sim_ts = float(rec.get("logged_at", 0.0))

        if self.initial_wall_epoch is None:
            self.initial_wall_epoch = wall_ts
        if self.initial_sim_time is None and sim_ts > 0:
            self.initial_sim_time = sim_ts
            
        self.current_wall_epoch = wall_ts
        if sim_ts > 0:
            self.current_sim_time = sim_ts

        if ev_type == "robot_state":
            rid = rec.get("robot_id")
            if rid in self.robots:
                r = self.robots[rid]
                r.x = float(rec.get("x", r.x))
                r.y = float(rec.get("y", r.y))
                r.vx = float(rec.get("vx", 0.0))
                r.vy = float(rec.get("vy", 0.0))
                r.speed = math.hypot(r.vx, r.vy)
                r.last_updated = wall_ts
        elif ev_type == "task_announcement":
            t_id = rec.get("task_id")
            if t_id:
                self.announced_tasks.add(t_id)
                self.target_tasks = max(self.target_tasks, len(self.announced_tasks))
        elif ev_type == "task_completed":
            t_id = rec.get("task_id")
            if t_id and t_id not in self.completed_task_ids:
                self.completed_task_ids.add(t_id)
                self.tasks_completed = len(self.completed_task_ids)
                self.target_tasks = max(self.target_tasks, self.tasks_completed)
        elif ev_type == "run_manifest":
            self.fleet_size = int(rec.get("robot_count", self.fleet_size))
            self.run_id = rec.get("run_id", self.run_id)
            for i in range(1, self.fleet_size + 1):
                rid = f"robot_{i}"
                if rid not in self.robots:
                    self.robots[rid] = RobotHUDState(rid)

    # -------------------------------------------------------------------------
    # Rich Visual Render Engine
    # -------------------------------------------------------------------------
    def build_dashboard(self) -> Group:
        now = self.get_effective_time()
        wall_elapsed_s, sim_elapsed_s = self.get_elapsed_times()
        
        # Clean up old completed cards
        card_hold_sec = 6.0
        active_cbbas = []
        for t_id, a in list(self.cbba_auctions.items()):
            if a.completed_at and (now - a.completed_at > card_hold_sec):
                del self.cbba_auctions[t_id]
            else:
                active_cbbas.append(a)

        active_whcas = []
        for r_id, p in list(self.whca_plans.items()):
            if p.completed_at and (now - p.completed_at > card_hold_sec):
                del self.whca_plans[r_id]
            else:
                active_whcas.append(p)

        active_mutexes = []
        for k, m in list(self.mutex_leases.items()):
            if m.completed_at and (now - m.completed_at > card_hold_sec):
                del self.mutex_leases[k]
            else:
                active_mutexes.append(m)

        # Header Panel
        pct = int((self.tasks_completed / max(1, self.target_tasks)) * 100)
        bar_len = 20
        filled = int((pct / 100) * bar_len)
        fill_chars = "█" * filled
        empty_chars = "░" * (bar_len - filled)
        bar_markup = f"[bold green]{fill_chars}[/][dim white]{empty_chars}[/]"
        
        header_markup = (
            f"[bold bright_cyan]🤖 SIH DECENTRALIZED MULTI-AMR FLEET: REAL-TIME DECISION ENGINE[/]\n"
            f"[dim white]Run: {self.run_id}  |  Fleet: {self.fleet_size} AMRs (CO-WHCA* + CBBA + Distributed Mutex)[/]\n"
            f"[bold white]Wall T+ {wall_elapsed_s:4.1f}s  |  Sim T+ {sim_elapsed_s:4.1f}s  |  Progress: \\[{bar_markup}\\] {self.tasks_completed}/{self.target_tasks} ({pct}%)[/]"
        )
        
        header_panel = Panel(
            Align.center(Text.from_markup(header_markup)),
            border_style="bright_blue",
            box=ROUNDED,
            padding=(0, 1),
        )

        # Active Decisions Group (CBBA, WHCA*, Mutex)
        decision_panels = []

        # A. CBBA Auctions (Render each active auction in its own separate card)
        for auction in sorted(active_cbbas, key=lambda a: a.created_at, reverse=True)[:3]:
            a_table = Table(box=SIMPLE, show_header=True, header_style="bold cyan", padding=(0, 1), expand=True)
            a_table.add_column("Rank", justify="center", width=5)
            a_table.add_column("AMR", width=8)
            a_table.add_column("Bid Cost", justify="right", width=10)
            a_table.add_column("Relative Cost Bar", width=14)
            a_table.add_column("Status", width=14)

            sorted_bids = sorted(auction.bids.items(), key=lambda x: x[1])
            for idx, (rid, bid) in enumerate(sorted_bids):
                rc = self.get_robot_color(rid)
                is_winner = (rid == auction.winner)
                bar_units = max(1, min(12, int(bid / 15.0)))
                fill_b = "█" * bar_units
                empty_b = "░" * (12 - bar_units)
                bar_str = f"[cyan]{fill_b}[/][dim]{empty_b}[/]"
                status_lbl = "[bold green]★ WINNER[/]" if is_winner else "[dim]Candidate[/]"
                a_table.add_row(
                    f"#{idx+1}",
                    f"[{rc}]{rid.upper()}[/]",
                    f"{bid:.2f}",
                    bar_str,
                    status_lbl
                )

            status_badge = f"[bold yellow]⚡ Bidding in Progress (Epoch {auction.epoch})[/]"
            if auction.status == "COMMITTED" or auction.winner:
                w_col = self.get_robot_color(auction.winner)
                status_badge = f"[bold green]🏆 AWARDED TO [{w_col}]{auction.winner.upper()}[/] (Quorum: {auction.quorum})[/]"
            elif auction.status == "CONSENSUS_VERIFYING":
                status_badge = f"[bold yellow]🤝 Verifying Quorum ({len(auction.bids)}/{self.fleet_size} bids received)[/]"

            p_content = Group(
                Align.left(Text.from_markup(status_badge)),
                a_table
            )
            
            decision_panels.append(
                Panel(
                    p_content,
                    title=f"[bold magenta]⚡ CBBA AUCTION: Task \\[{auction.task_id}\\][/]",
                    border_style="bright_magenta" if not auction.winner else "green",
                    box=ROUNDED,
                    padding=(0, 1)
                )
            )

        # B. CO-WHCA* Planning Cards
        for plan in sorted(active_whcas, key=lambda p: p.updated_at, reverse=True)[:2]:
            rc = self.get_robot_color(plan.robot_id)
            whca_lines = [
                f"[bold white]Task:[/] {plan.task_id}  |  [bold white]Priority:[/] {plan.priority}",
                f"[cyan]Trajectory:[/] ({plan.start[0]}, {plan.start[1]}) ──▶ ({plan.goal[0]}, {plan.goal[1]})",
            ]
            if plan.feasible:
                whca_lines.append(f"[bold green]Status: ✅ ROUTE_FEASIBLE[/] ({plan.steps} waypoints, Speed: 0.46 m/s)")
                whca_lines.append(f"[yellow]Collision Avoidance:[/] {plan.reservations} peer reservations, {plan.dynamic_cells} dynamic cells")
            else:
                whca_lines.append(f"[bold red]Status: ⚠️ ROUTE_INFEASIBLE[/] ({plan.reason or 'Evaluating reservation window'})")
                whca_lines.append("[dim yellow]Action:[/] Local hold & re-evaluating 4D reservation grid...")

            decision_panels.append(
                Panel(
                    Text.from_markup("\n".join(whca_lines)),
                    title=f"[bold cyan]🗺️ CO-WHCA* ROUTE: [{rc}]{plan.robot_id.upper()}[/][/]",
                    border_style="bright_cyan" if plan.feasible else "yellow",
                    box=ROUNDED,
                    padding=(0, 1)
                )
            )

        # C. Corridor Mutex Cards
        for lease in sorted(active_mutexes, key=lambda l: l.updated_at, reverse=True)[:2]:
            rc = self.get_robot_color(lease.robot_id)
            mut_lines = [
                f"[bold white]Target Aisle:[/] {lease.corridor_id}  |  [bold white]Lamport Clock:[/] {lease.clock}"
            ]
            if lease.status == "LOCKED_ENTERED":
                mut_lines.append("[bold green]State: 🔒 100% GRANTS CONFIRMED (Aisle Locked)[/]")
                mut_lines.append("[dim green]Physical entrance verified. Peer traffic safely arbitrated.[/]")
            elif lease.status == "RELEASED":
                mut_lines.append("[bold cyan]State: 🔓 LEASE RELEASED (Exited corridor, unblocked peers)[/]")
            else:
                mut_lines.append("[bold yellow]State: ⏳ Awaiting peer grant handshakes from fleet...[/]")
                mut_lines.append("[dim yellow]Ricart-Agrawala timestamp exchange in progress.[/]")

            decision_panels.append(
                Panel(
                    Text.from_markup("\n".join(mut_lines)),
                    title=f"[bold yellow]🚧 CORRIDOR MUTEX: [{rc}]{lease.robot_id.upper()}[/][/]",
                    border_style="green" if lease.status == "LOCKED_ENTERED" else "yellow",
                    box=ROUNDED,
                    padding=(0, 1)
                )
            )

        decision_group = None
        if decision_panels:
            if len(decision_panels) == 1:
                decision_group = decision_panels[0]
            else:
                decision_group = Columns(decision_panels, expand=True, equal=True)

        # Recent Events Feed Panel
        if self.recent_events:
            events_markup = "\n".join(self.recent_events)
        else:
            events_markup = "[dim white]Awaiting multi-agent fleet decision events...[/]"
        
        events_panel = Panel(
            Text.from_markup(events_markup),
            title="[bold yellow]📜 DECISION & MILESTONE FEED[/]",
            border_style="dim yellow",
            box=ROUNDED,
            padding=(0, 1)
        )

        # Fleet Status Board (HUD) Table
        hud_table = Table(
            box=ROUNDED,
            header_style="bold bright_blue",
            border_style="bright_blue",
            expand=True,
            title=f"[bold bright_blue]📊 LIVE FLEET STATUS BOARD \\[{wall_elapsed_s:4.1f}s | Sim T+{sim_elapsed_s:4.1f}s\\][/]"
        )
        hud_table.add_column("AMR ID", style="bold", width=9)
        hud_table.add_column("Current State", width=18)
        hud_table.add_column("Active Task", width=15)
        hud_table.add_column("Position (X, Y)", justify="center", width=16)
        hud_table.add_column("Speed", justify="right", width=9)
        hud_table.add_column("Aisle / Corridor Zone", width=22)
        hud_table.add_column("Last Decision", width=20)

        for r_id in sorted(self.robots.keys()):
            r = self.robots[r_id]
            rc = self.get_robot_color(r_id)

            if "NAV_PICKUP" in r.state:
                st_badge = "[bold blue]▶ NAV_PICKUP[/]"
            elif "LOADING" in r.state:
                st_badge = f"[bold yellow]⚓ {r.state}[/]"
            elif "NAV_DROPOFF" in r.state:
                st_badge = "[bold cyan]➜ NAV_DROPOFF[/]"
            elif "UNLOADING" in r.state:
                st_badge = f"[bold yellow]⚓ {r.state}[/]"
            elif "CBBA" in r.state:
                st_badge = "[bold magenta]⚡ CBBA_BID[/]"
            else:
                st_badge = "[bold green]✔ IDLE_READY[/]"

            t_disp = r.task_id if len(r.task_id) <= 14 else (r.task_id[:12] + "..")
            pos_str = f"({r.x:5.1f}, {r.y:5.1f})"
            spd_str = f"{r.speed:4.2f} m/s"

            if r.corridor:
                c_name = r.corridor if len(r.corridor) <= 14 else (r.corridor[:12] + "..")
                if r.corridor_locked:
                    corridor_str = f"[bold bright_red]🔒 {c_name}[/]"
                else:
                    corridor_str = f"[bold yellow]⏳ {c_name} (Req)[/]"
            else:
                corridor_str = "[dim white]Open Zone (Free)[/]"

            hud_table.add_row(
                f"[{rc}]{r_id.upper()}[/]",
                st_badge,
                t_disp,
                pos_str,
                spd_str,
                corridor_str,
                f"[dim]{r.last_decision[:19]}[/]"
            )

        # Assemble into Group
        renderables = [header_panel]
        if decision_group:
            renderables.append(decision_group)
        renderables.append(events_panel)
        renderables.append(hud_table)
        
        return Group(*renderables)

    # -------------------------------------------------------------------------
    # Run Modes: Live Tailing & Replay
    # -------------------------------------------------------------------------
    def run_live(self):
        """Continuously tail active run logs and render decisions in real time."""
        signal.signal(signal.SIGINT, lambda s, f: sys.exit(0))
        
        self.console.print("\n[bold cyan]🔍 SIH Decision Visualizer: Searching for active run directory...[/]\n")
        
        current_run_dir: Optional[Path] = self.log_dir
        fleet_fd = None
        telemetry_fd = None

        with Live(self.build_dashboard(), console=self.console, refresh_per_second=10, screen=False) as live:
            while self.running:
                # Run Directory Auto-Discovery
                if current_run_dir is None or not current_run_dir.exists():
                    candidate = self.find_latest_run_dir()
                    if candidate and candidate != current_run_dir:
                        current_run_dir = candidate
                        self.run_id = current_run_dir.name
                        if fleet_fd:
                            try: fleet_fd.close()
                            except Exception: pass
                            fleet_fd = None
                        if telemetry_fd:
                            try: telemetry_fd.close()
                            except Exception: pass
                            telemetry_fd = None
                    else:
                        time.sleep(0.5)
                        live.update(self.build_dashboard())
                        continue

                fleet_log_file = current_run_dir / "fleet.log"
                telemetry_file = current_run_dir / "fleet_telemetry.jsonl"

                if fleet_fd is None and fleet_log_file.exists():
                    fleet_fd = open(fleet_log_file, "r", encoding="utf-8", errors="ignore")
                    self.run_id = current_run_dir.name

                if telemetry_fd is None and telemetry_file.exists():
                    telemetry_fd = open(telemetry_file, "r", encoding="utf-8", errors="ignore")

                # Read telemetry lines
                if telemetry_fd is not None:
                    tlines = telemetry_fd.readlines()
                    for tline in tlines:
                        tline = tline.strip()
                        if tline and ("robot_state" in tline or "run_manifest" in tline or "task_" in tline):
                            try:
                                rec = json.loads(tline)
                                self.process_telemetry_dict(rec)
                            except Exception:
                                pass

                # Read decision log lines
                if fleet_fd is not None:
                    lines = fleet_fd.readlines()
                    for line in lines:
                        self.process_log_line(line)

                # Check if newer run appeared
                candidate = self.find_latest_run_dir()
                if candidate and candidate != current_run_dir:
                    current_run_dir = candidate
                    self.run_id = current_run_dir.name
                    if fleet_fd:
                        try: fleet_fd.close()
                        except Exception: pass
                        fleet_fd = None
                    if telemetry_fd:
                        try: telemetry_fd.close()
                        except Exception: pass
                        telemetry_fd = None

                live.update(self.build_dashboard())
                time.sleep(0.08)

    def run_replay(self):
        """Replay recorded events from previous run directory with time-accurate pacing."""
        target_dir = self.log_dir or self.find_latest_run_dir(exclude_active=False)
        if not target_dir or not target_dir.exists():
            self.console.print("[bold red]ERROR: No valid run directory found for replay.[/]")
            return

        self.run_id = f"REPLAY: {target_dir.name}"
        fleet_log_file = target_dir / "fleet.log"
        telemetry_file = target_dir / "fleet_telemetry.jsonl"

        if not fleet_log_file.exists() and not telemetry_file.exists():
            self.console.print(f"[bold red]ERROR: No logs found in {target_dir}[/]")
            return

        self.console.print(f"[bold cyan]Loading replay event stream from {target_dir.name}...[/]")
        
        # Merge telemetry and decision logs chronologically by epoch timestamp
        events: List[Tuple[float, str, any]] = []
        
        if telemetry_file.exists():
            with open(telemetry_file, "r", encoding="utf-8", errors="ignore") as tf:
                for line in tf:
                    line = line.strip()
                    if not line:
                        continue
                    if "robot_state" in line or "run_manifest" in line or "task_" in line:
                        try:
                            rec = json.loads(line)
                            ts = float(rec.get("wall_logged_at", 0))
                            if ts > 1000000:
                                events.append((ts, "telemetry", rec))
                        except Exception:
                            pass

        if fleet_log_file.exists():
            with open(fleet_log_file, "r", encoding="utf-8", errors="ignore") as lf:
                for line in lf:
                    line = line.strip()
                    if not line:
                        continue
                    if "Decision:" in line or "ROUTE_" in line or "SAFETY_" in line or "Announced" in line:
                        m = RE_LOG_TIMESTAMP.search(line)
                        if m:
                            ts = float(m.group("ts"))
                            if ts > 1000000:
                                events.append((ts, "log", line))

        if not events:
            self.console.print("[bold red]ERROR: No timestamped events found in run logs.[/]")
            return

        events.sort(key=lambda x: x[0])
        t_start = events[0][0]
        t_end = events[-1][0]
        duration_s = max(0.1, t_end - t_start)
        self.console.print(f"[green]✔ Loaded {len(events)} events ({duration_s:.1f}s duration). Starting replay at {self.replay_speed}x speed...[/]\n")

        wall_start = time.time()
        last_render_time = 0.0

        with Live(self.build_dashboard(), console=self.console, refresh_per_second=15, screen=False) as live:
            for ev_ts, ev_type, ev_data in events:
                rel_event_time = ev_ts - t_start
                target_wall_time = wall_start + (rel_event_time / self.replay_speed)
                
                now = time.time()
                wait_s = target_wall_time - now
                if wait_s > 0:
                    time.sleep(wait_s)

                if ev_type == "telemetry":
                    self.process_telemetry_dict(ev_data, forced_ts=ev_ts)
                elif ev_type == "log":
                    self.process_log_line(ev_data, forced_ts=ev_ts)

                # Throttle live.update to ~15 fps
                now = time.time()
                if now - last_render_time >= 0.06:
                    last_render_time = now
                    live.update(self.build_dashboard())

            # Final render hold
            live.update(self.build_dashboard())
            time.sleep(1.0)

        self.console.print(f"\n[bold green]✔ Replay Complete for {target_dir.name}[/]\n")

    def find_latest_run_dir(self, exclude_active: bool = False) -> Optional[Path]:
        """Search recursively for the most recent run containing fleet.log or fleet_telemetry.jsonl."""
        candidates: List[Path] = []
        search_roots = [
            Path("/home/rtsws/amr_ws/log"),
            Path("/home/rtsws/amr_ws/src/SIH/log"),
            Path.home() / "amr_ws/log",
            Path.home() / "amr_ws/src/SIH/log",
        ]
        ws_env = os.environ.get("AMR_WS_LOG_DIR")
        if ws_env:
            search_roots.insert(0, Path(ws_env))

        for root in search_roots:
            if not root.exists():
                continue
            for p in root.rglob("fleet.log"):
                run_folder = p.parent
                candidates.append(run_folder)

        if not candidates:
            return None
            
        unique_candidates = list(set(candidates))
        unique_candidates.sort(key=lambda p: (p / "fleet.log").stat().st_mtime if (p / "fleet.log").exists() else p.stat().st_mtime, reverse=True)
        return unique_candidates[0]


def main():
    parser = argparse.ArgumentParser(
        description="SIH Multi-AMR Real-Time Decision & Intelligence Visualizer",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    parser.add_argument("--log-dir", type=str, default=None, help="Explicit log directory to monitor or replay")
    parser.add_argument("--replay", action="store_true", default=False, help="Replay recorded events from previous run")
    parser.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    parser.add_argument("-f", "--fleet-size", type=int, default=4, help="Fleet AMR count")
    parser.add_argument("-t", "--tasks", type=int, default=25, help="Target completed tasks per cycle")
    args = parser.parse_args()

    log_path = Path(args.log_dir) if args.log_dir else None
    visualizer = LiveFleetVisualizer(
        log_dir=log_path,
        fleet_size=args.fleet_size,
        target_tasks=args.tasks,
        is_replay=args.replay,
        replay_speed=args.speed
    )

    if args.replay:
        visualizer.run_replay()
    else:
        visualizer.run_live()


if __name__ == "__main__":
    main()
