# Comprehensive Fleet Implementation Guide & System Specification

This guide describes the implemented SIH multi-AMR simulation, its ROS 2 interfaces, and the evidence from recorded runs. The [architecture proposal](Decentralized_Multi_AMR_Fleet_Architecture.md) gives the design goals for physical deployment.

- **Fleet coordination** runs per robot under namespaces such as `/robot_1`. CBBA allocates tasks, CO-WHCA* plans with space-time reservations, a distributed corridor mutex guards narrow aisles, and ORCA and the local safety supervisor shape velocity commands.
- **Shared simulation services** include the Gazebo server, the kinematic carrier, the Zenoh router, the task source, and telemetry. The one-host demo depends on these services. Robot coordination decisions remain in the per-robot agents.
- **Current desktop run** uses ROS 2 Jazzy, Gazebo Harmonic with Ogre2, and the kinematic LiDAR carrier. The desktop runner defaults to four AMRs, Zenoh, and a 0.46 m/s tracking profile. The ARM64 VMware configuration uses Ubuntu 24.04 and Gazebo Sim 8.16.0.

### Start here

The workspace needs the SIH overlay and the companion `warehouse_world_custom` directory under `~/amr_ws/src`. The fleet launcher uses `warehouse_world_custom/worlds/small_warehouse/warehouse_clean.sdf` and reads robot poses from `~/.config/sih_amr_poses.env`. For a new setup, see [one-time build and setup](README.md#one-time-build--setup). Keep any existing pose file to preserve calibrated dock starts.

To run the desktop dashboard and Gazebo GUI on the ARM64 VMware system:

```bash
python3 ~/amr_ws/src/SIH/scripts/run_mac_vm_data_collection.py --frontend --gui
```

Both runners default to one 12-task run with deterministic control, Zenoh, and the frontend and Gazebo GUI off. They enable random tasks, telemetry recording, and the temporary obstacle spawner. Use `--ml-shadow` to record ETA predictions with deterministic bids or `-ml` to let fresh ETA predictions adjust new CBBA bids. Use `--dds` for Cyclone DDS. The Mac VM runner disables NVIDIA offload automatically. Use `--help` with either runner for the full CLI.

The launcher starts the clock bridge and carrier, then spawns robots sequentially. Each robot must pass entity, interface, and Gazebo position/yaw checks before the desktop runner's three-second settling pause. The launcher rechecks every dock pose before starting the fleet nodes. The first desktop run uses ROS domain `11` and subsequent runs use `10 + (run_index % 40)`. Use the domain printed by the runner when inspecting ROS topics. The separate `launch_four_lite.sh` workflow uses the minimal TurtleBot launch path, defaults to Cyclone DDS and domain `42`, and has a 20-second settle default.

### Warehouse assets and transfer

The active SDFormat 1.10 world is `~/amr_ws/src/warehouse_world_custom/worlds/small_warehouse/warehouse_clean.sdf`. The Gazebo world name is `default`. The SDF defines the static warehouse, charging pads, and a 0.02-second maximum physics step. The fleet launcher adds the robots and the kinematic carrier at runtime.

Transfer the companion directory as a ZIP with its `models/`, `worlds/`, `maps/`, and upstream `LICENSE`. Preserve the directory layout because the active SDF uses a `file://models/...` shelf-mesh URI and that mesh uses relative texture paths. To open the extracted world directly with Gazebo Harmonic:

```bash
cd /path/to/warehouse_world_custom
export GZ_SIM_RESOURCE_PATH="$PWD:$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r worlds/small_warehouse/warehouse_clean.sdf
```

For a fleet run, put the extracted directory beside `src/SIH` or set `WAREHOUSE_DIR` to its root. The collector's `--world PATH` selects the SDF. The resource root still controls where Gazebo resolves the world assets.

---

## 1. Recorded Validation

### 1.1 ARM64 VMware GUI run

The user-operated desktop run on **2026-12-25** used commit `f7d3cbf`, four AMRs, Zenoh on domain 11, the kinematic LiDAR carrier, and Ogre2. All four robots passed their initial checks within 29 seconds. The launcher reverified their dock poses before the fleet started at about 32 seconds.

- **Task progress:** 10 of 12 target tasks completed before the launch exited with status 130. Telemetry recorded zero task failures and valid localization for each robot in its final sample. Robot 2 completed two stall-recovery retreats.
- **Timing:** robot-state samples span about 23 minutes 41 seconds of wall time and 25 minutes 59 seconds of simulation time, or about 1.10× average RTF.
- **Runtime observations:** Gazebo emitted VMware 3D and EGL warnings while the GUI remained usable in the operator's visual check. The final periodic carrier report showed 97.7% successful pose requests. The 12-task cycle and collision metrics still require a complete ARM64 run and a dedicated telemetry audit.

Run records are under `~/amr_ws/log/sih_data_collection/desktop_data_collection_20261225_144538/desktop_run_001_20261225_144538/`.

The next sections retain the previously reported AMD64 benchmark figures. The one- and two-run baselines predate the 40-run campaign. The tables describe those historical samples and hardware.

### 1.2 ARM64 ML Scoring Pilot

The 2026-12-30 pilot used the native VMware guest, Gazebo Harmonic/Ogre2, four AMRs at 0.46 m/s, the kinematic LiDAR carrier, Zenoh, headless operation, and the default unthrottled physics profile. All reported completions are unique tasks with an observed `COMPLETED` execution record.

| Mode and local start time (IST) | Seed | Completed | Fresh ETA at freeze | Bids changed by ML | Simulated makespan | Wall time from invocation |
|---|---:|---:|---:|---:|---:|---:|
| Baseline 16:44:48 | 1001 | 25 | — | — | 3,088.2 s | 34m 32s |
| ML scoring 17:19:45 | 1001 | 25 | 36/58 | 20/58 | 3,051.6 s | 34m 46s |
| ML scoring 17:54:38 | 1002 | 25 | 51/65 | 38/65 | 2,699.4 s | 31m 10s |

Simulated makespan is measured from the first task announcement to the 25th completion. The denominator for ETA coverage is new competitive local bid freezes. Comparing the seed-1001 runs, task geometries matched for all 36 announcements. Scoring completed 36.6 simulation seconds sooner and took about 14 seconds more wall time. The seed-1002 baseline stopped during startup, so its ML run remains unpaired.

The two scoring runs had no logged failed tasks, duplicate executors, or collision events. The second run logged three completed retreats. The adjusted scores matched nine and eighteen committed winning bids, respectively. In seed 1002, `rnd_task_002` shows a rank reversal within the observed auction. Robot 4's nominal bid of 181.63 became 200.54, above robot 2's unchanged 194.67, and the fleet committed robot 2 with 4/4 quorum. One matched seed and these pilot traces establish scoring behavior. An estimate of the performance effect requires more completed pairs.

The two scoring runs are in `desktop_data_collection_20261230_171945_720119_ml_scoring/` under the collection log root. The baseline and interrupted startup are in `desktop_data_collection_20261230_164448_395565_deterministic_baseline/`.

### 1.3 Historical AMD64 Multi-Run Results

The historical tables report a one-run baseline, a two-run baseline, and a 40-run AMD64 campaign at the **0.46 m/s** speed profile. The 40-run campaign reported **988 completed tasks** and **685,115 pose samples**.

| Measurement Metric | Single-Run Baseline (20 tasks) | 2-Cycle Baseline (40 tasks) | **40-Run Fleet Benchmark (988 tasks)** |
|---|---|---|---|
| **Evaluated Runs** | 1 Run | 2 Consecutive Runs | **40 Full Benchmark Runs** |
| **Completed Tasks** | 20 / 20 (100%) | 40 / 40 (100%) | **988 Tasks** (Avg 24.7 tasks/run) |
| **Inter-Robot Collisions** | **0** | **0** | **0 (Zero Collisions)** |
| **Obstacle Collisions** | **0** | **0** | **0 (Zero Collisions)** |
| **Robot Tilt / Tumble Incidents** | 0 | 0 | **0** |
| **Invalid Localization Samples** | 0 | 0 | **0** |
| **Mean Map $\leftrightarrow$ Gazebo Pose Error** | 1.88 cm | 1.84 cm | **2.40 cm** |
| **Median Pose Error** | 1.72 cm | 1.70 cm | **2.75 cm** |
| **95th Percentile Error (P95)** | 4.82 cm | 4.79 cm | **5.52 cm** |
| **99th Percentile Error (P99)** | 5.91 cm | 5.86 cm | **6.44 cm** |
| **Maximum Pose Discrepancy** | 24.81 cm | 24.81 cm | **13.80 cm** |
| **Samples within 5 cm Error** | 97.07% | 96.92% | **93.54%** |
| **Samples within 10 cm Error** | 99.62% | 99.64% | **99.99%** |
| **Samples within 15 cm Error** | — | — | **100.00%** |
| **Total Pose Samples Evaluated** | 19,250 | 38,519 | **685,115 Samples** |

---

### 1.4 Pose Stability & Quarterly Drift Analysis (685,115 Samples)

The historical audit grouped 685,115 pose samples across 40 runs into four chronological quarters to assess whether map-to-Gazebo pose error increased during the runs:

| Temporal Quarter | Evaluated Samples ($N$) | Mean Pose Error | Stability Assessment |
|---|---|---|---|
| **Quarter 1 (Q1: 0% – 25% run time)** | 171,267 samples | **2.50 cm** | Baseline reference from initial departure |
| **Quarter 2 (Q2: 25% – 50% run time)** | 171,283 samples | **2.41 cm** | Fully stable across active task cycles |
| **Quarter 3 (Q3: 50% – 75% run time)** | 171,274 samples | **2.33 cm** | Stable, slight error reduction from dock alignments |
| **Quarter 4 (Q4: 75% – 100% run time)** | 171,291 samples | **2.37 cm** | 0.13 cm below the first-quarter mean |

Mean pose error stayed between 2.33 cm and 2.50 cm across the four reported quarters. The audit reported 99.99% of samples within 10 cm. Dock-confirmed anchors reset the odometry-to-map transform; the stability figures describe the sampled runs.

---

### 1.5 Speed Profiles, Task Durations & Fleet Throughput Metrics

The following metrics quantify kinematics, task execution durations, and wall-time throughput derived from the 40-run telemetry dataset:

#### A. Kinematic Speed Distribution
- **Nominal Certified Speed Profile**: **0.46 m/s** (`physical_max` profile, TurtleBot 4 ceiling).
- **Mean Active Speed**: **0.303 m/s** (incorporating turning pivots, deceleration ramps, dock alignment, and corridor approach zones).
- **Median Active Speed**: **0.449 m/s** (AMRs cruise at nominal 0.45–0.46 m/s on straightaways).
- **95th Percentile Speed (P95)**: **0.460 m/s**.
- **Max Commanded Speed**: **0.460 m/s** (strictly bounded by hardware envelope; zero overshoot).

#### B. Task & Cycle Execution Durations
- **Individual Task Wall Duration**:
  - **Mean Task Duration**: **158.64 seconds** ($\approx 2.64\text{ minutes}$)
  - **Median Task Duration**: **147.18 seconds** ($\approx 2.45\text{ minutes}$)
  - **Min / Max Duration**: **26.12 s** (short adjacent aisle transfer) / **1165.05 s** (long diagonal transit with charging dwell)
- **Individual Task Simulation Duration**:
  - **Mean Sim Duration**: **712.47 seconds** ($\approx 11.87\text{ sim minutes}$)
  - **Median Sim Duration**: **667.30 seconds**
- **20-Task Run Cycle Execution Time**:
  - **Mean Cycle Wall Time**: **1078.75 seconds** ($\mathbf{\approx 17.98\text{ wall minutes}}$ per 20 tasks)
  - **Median Cycle Wall Time**: **1044.88 seconds** ($\mathbf{\approx 17.41\text{ wall minutes}}$ per 20 tasks)
  - **Mean Cycle Simulation Time**: **4844.14 seconds** ($\approx 80.74\text{ sim minutes}$)

#### C. Simulation Real-Time Factor (RTF) & Fleet Throughput
- **Mean Real-Time Factor (RTF)**: **$4.495\times$** (simulation executes $\approx 4.5\times$ faster than wall clock due to decoupled kinematic simulation and headless rendering).
- **Fleet Task Completion Rate (Wall Time)**: **1.37 tasks / minute** ($\mathbf{\approx 82.4\text{ completed tasks / hour}}$ across the 4-AMR fleet).
- **Fleet Task Completion Rate (Sim Time)**: **0.31 tasks / minute** ($\approx 18.4\text{ tasks / hour}$ in continuous physical simulated time).

---

## 2. Operating Envelope & Warehouse Geometry

### 2.1 Velocity Profiles (`velocity_profiles.py`)
The repository labels its velocity profiles for TurtleBot 4 physical fidelity or synthetic simulation use. These labels describe the software configuration.

```python
PROFILES = {
    "physical_fidelity": VelocityProfile(nominal=0.31, max=0.46, tier="PHYSICAL_FIDELITY", certified=True),
    "physical_max":      VelocityProfile(nominal=0.46, max=0.46, tier="PHYSICAL_FIDELITY", certified=True), # DEFAULT
    "synthetic_0_75":    VelocityProfile(nominal=0.75, max=0.75, tier="SYNTHETIC_UNCERTIFIED", certified=False),
    "synthetic_1_00":    VelocityProfile(nominal=1.00, max=1.00, tier="SYNTHETIC_UNCERTIFIED", certified=False),
}
```

### 2.2 Warehouse Physical Dimensions & Clearances
- **Global Map Grid**: $90 \times 120$ cells at **0.5 m resolution** (origin: $x = -22.5\text{ m}, y = -30.0\text{ m}$).
- **AMR Planning Footprint**: Circular diameter **0.56 m** (radius $r = 0.28\text{ m}$; physical carrier collision radius $r_{\text{carrier}} = 0.17\text{ m}$).
- **Narrow Storage Aisles**: Width = **1.1554 m**.
  - Side clearance for 0.56 m footprint: $(1.1554 - 0.56) / 2 = \mathbf{0.2977\text{ m}}$ on each side.
  - Aisle passage rule: Strictly **single-AMR occupancy**. The configured corridor policy admits one AMR at a time to those protected aisles.
- **Main Highway Corridors**: Width = **3.0 m to 4.5 m**, permitting multi-lane bidirectional traffic governed by 4D space-time reservations (WHCA*) and reciprocal velocity obstacles (ORCA).

### 2.3 Dynamic Time-Space Slot Duration
The reservation manager derives trajectory-intent slot durations ($\Delta t$) from the configured tracking speed:
$$\Delta t = \frac{\text{cell\_size}}{\text{tracking\_speed}} = \frac{0.5\text{ m}}{0.46\text{ m/s}} \approx 1.087\text{ seconds}$$
This maps one grid step to its nominal travel time at the configured tracking speed. Turning, safety limits, and waits can make physical traversal take longer.

---

## 3. End-to-End Decentralized System Architecture

`sih_amr_interfaces` defines the messages and services; `sih_amr_fleet` contains the nodes, launch files, maps and scenarios. `fleet.launch.py` starts a consolidated `robot_agent_process` for each robot, and the carrier spawn launch brings up that robot's localization and sensor interfaces. Gazebo publishes simulated LiDAR through `ros_gz_bridge`. The shared carrier consumes safety-approved velocities and publishes odometry and benchmark pose telemetry. The dashboard and JSONL logger observe the fleet. Live route and safety decisions use robot state, peer intents, and sensor data.

```text
+-------------------------------------------------------------------------------------------------------+
|                                    DECENTRALIZED P2P FLEET STACK                                      |
|                                                                                                       |
|  [Random Task Generator] --------> [/fleet/task_announcement] + [/{rid}/task_inbox]                   |
|                                            |                                                          |
|                                            v                                                          |
|  [cbba_node] <-----------------------> Two-Phase CBBA Consensus (BID / CLAIM Quorum)                  |
|        |                               (2.0s settle window, capacity-one serial gate)                 |
|        v (local task_assignment)                                                                      |
|  [task_execution_node] --------------> EN_ROUTE_PICKUP -> PICKUP_WAIT ->                              |
|        |                               EN_ROUTE_DROPOFF -> DROPOFF_WAIT -> COMPLETED                  |
|        v                                                                                              |
|  [whca_planner_node] <---------------> Rolling Horizon Space-Time A* (12 slots, 0.5m grid)            |
|        |                               + Reverse-BFS Distance Heuristic + Peer Intent Reservations    |
|        v (planned_route)                                                                              |
|  [corridor_mutex_node] <-------------> Ricart-Agrawala Lamport Mutex (Single-Lane Aisles)             |
|        |                               (REQUEST / GRANT / ENTER / EXIT / CANCEL)                      |
|        v (corridor_motion_allowed, speed_cap)                                                         |
|  [path_follower_node] ---------------> Lookahead Guidance, In-Place Angular Gate, Task Decel Ramps,   |
|        |                               Anti-Stall Detection & Reverse Retreat Recovery                |
|        v (cmd_vel_desired)                                                                            |
|  [orca_node] ------------------------> Reciprocal Velocity Obstacles (RVO/ORCA)                       |
|        |                               2D CPA, Uncertainty Inflation, Priority-Aware Yield      |
|        v (cmd_vel_candidate)                                                                          |
|  [safety_supervisor_node] -----------> 10 Hz Local Velocity Safety Arbiter                    |
|        |                               Directional LiDAR Sector Guard, Hard Braking Envelope, E-Stop   |
|        v (safety-approved /{rid}/cmd_vel)                                                             |
+--------|----------------------------------------------------------------------------------------------+
         |
         v
+-------------------------------------------------------------------------------------------------------+
|                                SIMULATION BACKEND & HARDWARE ABSTRACTION                              |
|                                                                                                       |
|  [kinematic_carrier_node] (50 Hz)                                                                     |
|    - 50 Hz deterministic planar forward integration                                                   |
|    - Subdivided swept-footprint circular collision check against shelves, walls, and peer AMRs        |
|    - Synthesizes /{rid}/odom (wheel odometry)                                                         |
|    - Emits DockProtocol.CONFIRMED on dock contact verification                                        |
|    - Synchronizes pose vectors via gz.transport13 (/world/default/set_pose_vector)                    |
|                                                                                                       |
|  [Gazebo Harmonic Server] (5 Hz GPU LiDAR Ray-Tracing)                                                |
|    - Renders ray-traced LaserScan from carrier models                                                 |
|    - Publishes sensor streams on /{rid}/scan                                                          |
+-------------------------------------------------------------------------------------------------------+
```

### 3.1 Dual-Path Transport Pattern (Typed Fleet Topics + Robot Inboxes)
Task announcements and CBBA consensus use two delivery paths to reduce the impact of missed messages:
1. **Public Typed Topic**: Standard ROS 2 custom message topic (e.g. `/fleet/task_consensus`, `/fleet/task_announcement`) for broadcast auditing and telemetry.
2. **Private JSON Inboxes**: Dedicated, point-to-point standard string inboxes (e.g. `/{rid}/consensus_inbox`, `/{rid}/task_inbox`) fanning out verified JSON payloads directly to specific participants.

### 3.2 ROS 2 Middleware and Localhost Topology

The desktop and laptop data-collection runners select `rmw_zenoh_cpp` by default. The launch script starts `rmw_zenohd` when a router process is absent. The [Zenoh session config](src/sih_amr_fleet/config/zenoh_session_config.json5) runs sessions in peer mode. They connect to `tcp/localhost:7447` and listen on ephemeral localhost ports (`tcp/localhost:0`). Multicast scouting and shared memory are disabled; gossip, timestamping, and unicast QoS are enabled. These settings scope the documented workflow to one host.

`--dds` selects `rmw_cyclonedds_cpp` and the [Cyclone DDS profile](src/sih_amr_fleet/config/cyclonedds.xml). The fleet shell launcher also supports explicit `SIH_RMW_IMPLEMENTATION` selection, including Fast DDS with UDPv4 or its supplied profile. All participants in a run need the same middleware and ROS domain.

---

## 4. Node Specifications & Communication Contracts

This table lists the main interfaces and nominal callback schedules. Relative topic names resolve within the robot namespace. Transport and callback timing can vary under load.

| Node | Input Topics | Output Topics | Rate / Trigger | Primary Responsibility |
|---|---|---|---|---|
| `kinematic_carrier_node` | `/{rid}/cmd_vel`, `/clock` | `/{rid}/odom`, `/fleet/dock_protocol`, `/simulation/true_pose` | 50 Hz | Deterministic forward kinematic integration, swept-footprint collision gate, Gazebo carrier model pose updates. |
| `localization_node` | `/{rid}/odom`, `/fleet/dock_protocol` | `/{rid}/state`, `/fleet/robot_state`, `amcl_pose` | On odometry input | Maps raw odometry into global `map` frame; transforms body twists to map velocities; resets frame origin on dock confirmation. |
| `local_costmap_node` | `/{rid}/scan` | `local_costmap`, `nearest_obstacle_m` | On LiDAR input | Maintains 2D robot-centric occupancy grid and nearest-obstacle distance from ray-traced LiDAR returns. |
| `blockage_detector_node` | `/{rid}/state`, `local_costmap`, `/fleet/robot_state` | `/fleet/blockage_observation` | On local costmap input | Detects persistent dynamic obstacles ($\ge 5$ frames); filters static shelves, walls, docks, and peer robot halos. |
| `peer_tracker_node` | `/fleet/robot_state` | `peer_tracks` | 5 Hz (update on rx) | Tracks peer poses/velocities using constant-velocity Kalman filters; grows covariance trace under packet loss. |
| `health_node` | `peer_tracks`, `/fleet/safety_state`, `charging/battery_percent` | `/fleet/health`, `status` | 2 Hz | Evaluates peer communication leases, monitors hardware health, and broadcasts fleet liveliness heartbeats. |
| `cbba_node` | `/fleet/task_announcement`, `/{rid}/task_inbox`, `/fleet/task_consensus`, `/{rid}/consensus_inbox`, `state`, `/fleet/task_execution_status`, `/fleet/health` | `/fleet/task_consensus`, `/{rid}/consensus_inbox`, `task_assignment`, `/fleet/task_receipt` | 2 Hz (timer) + Event | Executes two-phase decentralized CBBA task allocation (BID + CLAIM quorum) with auction value freezing and capacity-one gating. |
| `task_execution_node` | `task_assignment`, `state`, `charging/low_battery` | `/fleet/task_execution_status`, `task_execution_status`, `docking/need_dock` | 10 Hz | Manages multi-stage task lifecycle transitions (`EN_ROUTE_PICKUP` $\rightarrow$ `PICKUP_WAIT` $\rightarrow$ `EN_ROUTE_DROPOFF` $\rightarrow$ `DROPOFF_WAIT` $\rightarrow$ `COMPLETED`). |
| `whca_planner_node` | `state`, `task_assignment`, `task_execution_status`, `/fleet/trajectory_intent`, `/fleet/blockage_observation`, `/fleet/corridor_protocol`, `docking/target` | `planned_route`, `path` | 1 Hz | Generates 12-slot rolling horizon Space-Time A* routes using reverse-BFS heuristic, reservation avoidance, and start-cell snapping. |
| `reservation_manager_node`| `planned_route` | `/fleet/trajectory_intent` | 0.75 s timer | Broadcasts reservations while the current route remains feasible and unexpired. Each intent has a 1.5 s TTL. |
| `corridor_mutex_node` | `planned_route`, `state`, `/fleet/corridor_protocol`, `entrance_clear`, `peer_tracks`, `/fleet/health` | `/fleet/corridor_protocol`, `corridor_motion_allowed`, `corridor_speed_cap`, `corridor_protected` | 10 Hz | Implements Ricart–Agrawala distributed mutual exclusion with Lamport logical clocks for narrow single-lane aisle access. |
| `path_follower_node` | `state`, `planned_route`, `corridor_motion_allowed`, `corridor_speed_cap`, `corridor_protected`, `/fleet/safety_state`, `/fleet/task_execution_status`, `nearest_obstacle_m`, `reverse_clearance_m`, `docking/target` | `cmd_vel_desired`, `/fleet/recovery_event` | 10 Hz | Lookahead waypoint guidance, in-place rotation gating, arrival deceleration ramps, stall detection, and reverse retreat recovery. |
| `orca_node` | `state`, `cmd_vel_desired`, `peer_tracks` | `cmd_vel_candidate` | 10 Hz | Optimal Reciprocal Collision Avoidance (ORCA) approximation with 2D CPA calculation and Kalman covariance radius inflation. |
| `safety_supervisor_node` | `state`, `scan`, `cmd_vel_candidate`, `emergency_stop` | `cmd_vel`, `/fleet/safety_state`, `entrance_clear`, `reverse_clearance_m` | 10 Hz | Final local velocity arbiter enforcing directional LiDAR cone safety, dynamic braking distance, and E-stop overrides. |
| `charging_pad_node` | `odom`, `/fleet/dock_protocol` | `charging/is_docked`, `charging/battery_percent`, `charging/low_battery`, `charging/battery_state`, `charging/docking_status`, `/fleet/dock_protocol` | 5 Hz | Evaluates dock entry alignment, simulates battery charge/discharge dynamics, and emits confirmed dock anchors. |
| `docking_coordinator_node` | `/fleet/dock_protocol`, `docking/need_dock`, `/fleet/robot_state` | `/fleet/dock_protocol`, `docking/target`, `docking/final_active` | 10 Hz | Decentralized dock resource arbitration using replicated Lamport lease tables (`DockLeaseTable`). |
| `data_collection_node` | Selected fleet and per-robot topics, ROS logs, and Gazebo pose data | `fleet_telemetry.jsonl` | Event-driven + 1 Hz diagnostics timer | Records structured JSONL for post-run analysis and dataset export. |

---

## 5. Algorithmic Deep Dives, Decision Pipelines & Concrete Examples

---

### 5.1 Decentralized Task Allocation: Two-Phase CBBA (`cbba_node.py`)

#### A. Mathematical Formulation
Each AMR independently computes its bid for an announced task:
$$\text{dist\_pickup} = \text{A}^*_{\text{static}}(\mathbf{p}_{\text{AMR}}, \mathbf{p}_{\text{pickup}})$$
$$\text{dist\_dropoff} = \text{A}^*_{\text{static}}(\mathbf{p}_{\text{pickup}}, \mathbf{p}_{\text{dropoff}})$$
$$\text{travel\_dist} = \text{dist\_pickup} + \text{dist\_dropoff}$$
$$\text{base\_bid} = \frac{\text{travel\_dist}}{\max(v_{\text{nominal}}, 0.1)}$$
$$\text{calculated\_bid} = \max\left(1.0, \text{base\_bid} - \frac{\text{priority}}{100.0} \times 10.0\right)$$

If the robot is currently busy executing another task:
$$\text{final\_bid} = \text{calculated\_bid} + \text{BUSY\_BID\_FLOOR} \quad (\text{BUSY\_BID\_FLOOR} = 10000.0)$$

#### B. Auction Epoch & Value Freezing
To prevent moving AMRs from changing their bids mid-auction (which destroys consensus convergence):
- `freeze_auction_value(cache, task_id, value)` caches the initial bid value for the current auction. The node can invalidate cached values as auction or owner state changes.

#### C. Two-Phase Quorum Protocol
1. **Phase 1 (BID Broadcast)**: Every participant publishes its own bid:
   $$\text{TaskConsensus}(\text{event}=\text{BID}, \text{winner}=\text{self\_id}, \text{bid}=\text{own\_bid}, \text{epoch}=1)$$
2. **Settling Window ($2.0\text{ s}$)**: The auction waits for `consensus_settle_s = 2.0s` to allow bids to arrive before evaluating claims. Expected participants must still satisfy the commit checks.
3. **Phase 2 (CLAIM Derivation & Broadcast)**:
   - Replicas independently filter candidate bids ($\text{bid} < \text{BUSY\_BID\_FLOOR}$).
   - The winner is derived deterministically:
     $$\text{winner} = \arg\min_{v \in \text{candidates}} (v.\text{winning\_bid}, v.\text{winner\_robot\_id})$$
   - Each robot broadcasts its derived claim:
     $$\text{TaskConsensus}(\text{event}=\text{CLAIM}, \text{winner}=\text{winner\_id}, \text{bid}=\text{min\_bid}, \text{epoch}=1)$$
4. **Commit Gate (Unanimous Quorum)**:
   - Local assignment is dispatched **ONLY IF**:
     - All expected participants have submitted matching `CLAIM` messages with the exact same `(winner_id, winner_session, winning_bid, epoch)`.
     - Zero conflicting claims exist.
   - If winner is `self`, `task_assignment` is published locally to `task_execution_node`.

#### D. Concrete Scenario Walkthroughs

##### Scenario 1: Clean Task Allocation Among 4 AMRs
- **Setup**: Task `T1` announced (Pickup at North Aisle, Dropoff at South Bay, Priority = 50).
  - AMR1 is at North Aisle ($d = 12\text{ m} \rightarrow \text{bid} = 21.09$).
  - AMR2 is at South Bay ($d = 65\text{ m} \rightarrow \text{bid} = 136.30$).
  - AMR3 is at Central Corridor ($d = 38\text{ m} \rightarrow \text{bid} = 77.61$).
  - AMR4 is at Dock ($d = 72\text{ m} \rightarrow \text{bid} = 151.52$).
- **Phase 1**: All 4 AMRs broadcast their individual bids on `/fleet/task_consensus`.
- **Settling**: 2.0 seconds elapse. Every AMR receives all 4 bids.
- **Phase 2**: Each AMR independently identifies $\min(\text{bids}) = \text{AMR1}$ (bid = 21.09). All 4 AMRs broadcast `CLAIM(winner=AMR1, bid=21.09)`.
- **Commit**: AMR1 observes 4/4 unanimous matching claims. AMR1 dispatches `task_assignment` to its local executor and transitions to `EN_ROUTE_PICKUP`. AMRs 2, 3, and 4 record AMR1 as the busy owner.

##### Scenario 2: Tie-Breaking Under Identical Travel Distance
- **Setup**: Two AMRs (AMR2 and AMR3) are positioned at equidistant symmetric locations from task `T2` ($\text{bid} = 45.00$).
- **Resolution**: `min(candidates, key=lambda v: (v.winning_bid, v.winner_robot_id))` evaluates the lexicographical robot ID. Replicas with the same candidate set select AMR2, and the claim quorum controls when it can commit.

##### Scenario 3: Busy Fleet Participation
- **Setup**: AMR1 is executing `T1`. Task `T2` is announced.
- **Handling**: AMR1 calculates bid = $25.0 + 10000.0 = 10025.0$. AMR1 publishes this busy bid.
- **Result**: AMR1 participates in the consensus so AMRs 2, 3, and 4 can form a full 4/4 quorum without stalling on missing participant timeouts.

---

### 5.2 Conflict-Oriented 4D Space-Time Path Planning: CO-WHCA* (`whca_planner_node.py`, `algorithms.py`)

#### A. State Space & Search Formulation
- **Search Space**: Time-expanded grid state $(x, y, t)$, where $(x, y)$ are grid coordinates on the 0.5 m grid and $t \in [0, \text{horizon}]$ ($\text{horizon} = 12\text{ slots} \approx 13.04\text{ s}$).
- **Valid Actions**: Cardinal translations $\{(\pm 1, 0), (0, \pm 1)\}$ and stationary wait $(0, 0)$ at time $t+1$.

#### B. Reverse-BFS / Dijkstra Distance Heuristic
Naive Manhattan distance fails in warehouse environments because navigating around shelf aisles temporarily requires moving away from the goal in Manhattan space. With stationary `WAIT` available, naive A* would choose 12 consecutive WAITs, deadlocking the robot.
- **Solution**: WHCA* runs a backward Dijkstra search from the goal $(g_x, g_y)$ over the static 2D grid:
  $$\text{dist\_to\_goal}[u] = \min_{(u, v) \in E} (\text{dist\_to\_goal}[v] + 1 + \text{proximity\_penalty}(v))$$
- This precomputes the true static obstacle-aware distance to goal for every reachable cell.

#### C. Proximity & Heading Penalties
$$\text{proximity\_penalty}(x, y) = \begin{cases} 4 & \text{if adjacent to obstacle (Chebyshev dist } = 1) \\ 1 & \text{if near obstacle (Chebyshev dist } = 2) \\ 0 & \text{in open main highway} \end{cases}$$
$$\text{turn\_penalty} = \begin{cases} 1.5 \times (1.0 - \cos(\Delta \theta)) & \text{at } t = 0 \text{ (align with current AMR yaw)} \\ 0.35 & \text{at } t > 0 \text{ (penalize path zig-zags)} \end{cases}$$

#### D. Dynamic Conflict Resolvability Index & Anti-Deadlock Priority Inversion
Standard WHCA* uses static robot ID priority order (e.g. `robot_1` $>$ `robot_2` $>$ `robot_3` $>$ `robot_4`). In narrow aisles or constrained bottleneck junctions, static ordering causes the fatal **Boxed-In Yielder Deadlock**: if a lower-priority AMR is trapped with a wall or peer immediately behind it, static WHCA* commands it to yield and reverse, which it physically cannot do, freezing the fleet.

**CO-WHCA* resolves this by dynamically calculating the Conflict Resolvability Index**:
$$\text{Resolvability}(R) = \begin{cases} -1000.0 & \text{if holding corridor mutex (owns right-of-way)} \\ -500.0 - 100 \times (d_{\text{thresh}} - d_{\text{rear}}) & \text{if } d_{\text{rear}} < 2.5\text{ m (boxed-in AMR)} \\ 10.0 \min(d_{\text{rear}}, 10.0) + 3.0 \min(N_{\text{lateral}}, 4) - 0.5 \text{detour} & \text{otherwise} \end{cases}$$

- **Dynamic Priority Assignment**:
  - If $\text{Resolvability} < -100.0$ or AMR holds the corridor mutex: $\mathbf{\text{Priority} = 150}$ (Elevated right-of-way).
  - Otherwise: $\mathbf{\text{Priority} = 100}$ (Normal yielding status).
- **The Boxed-In Inversion Rule**: When a conflict occurs between two AMRs, the AMR with higher resolvability (safe rear clearance, lateral bypass cells) yields to the constrained AMR, regardless of robot ID.

#### E. Space-Time Conflict Detection (`detect_space_time_conflicts`)
Before executing the forward space-time search, CO-WHCA* evaluates candidate trajectories against all active peer intents on `/fleet/trajectory_intent` to isolate two distinct conflict topologies:
1. **Vertex Conflicts**: Two AMRs occupying the same spatial cell at identical time slot:
   $$\max(|x_a - x_b|, |y_a - y_b|) \le \text{buffer\_cells} \quad \text{at time } t$$
2. **Edge-Swap Conflicts**: Two AMRs traversing the same edge in opposite directions between $t$ and $t+1$:
   $$(p_{a, t} = p_{b, t+1}) \land (p_{a, t+1} = p_{b, t}) \quad \text{with } p_{a, t} \ne p_{a, t+1}$$

When a winning peer trajectory is identified, CO-WHCA* injects localized temporal constraints $(cx, cy, t_{\text{conf}} \pm \Delta t)$ only into the yielder's search space, allowing the yielder to smoothly delay entry, branch laterally, or hold at a safe waypoint.

#### F. Dynamic Space-Time Conflict Resolution & Boundary Snapping
- **Cell Reservations**: A candidate transition to $(x, y, t+1)$ is rejected if $(x, y, t+1)$ is reserved by a peer AMR or falls within the peer's Chebyshev reservation buffer ($\text{buffer} = 3\text{ cells}$).
- **Stationary Peer Horizon Extrusion**: A peer seen within the last 3 seconds and tracked as stationary for at least 1 second gets a reservation at its current cell for up to 12 slots.
- **Start Cell Boundary Snapping**: If continuous localization places an AMR slightly inside a shelf boundary cell due to quantization, WHCA* snaps the start search cell to the nearest free cardinal neighbour, preventing permanent startup plan infeasibility.

#### G. Concrete Scenario Walkthroughs

##### Scenario 1: Trailing Behind a Slower Moving Peer
- **Setup**: AMR1 is travelling North along Main Aisle at $0.46\text{ m/s}$. AMR2 is 3 cells behind AMR1, moving in the same direction.
- **Planning**: AMR1 publishes reservations at $[(c_1, t_1), (c_2, t_2), (c_3, t_3), \dots]$.
- **Execution**: When AMR2 plans, cell $(c_1, t_1)$ is blocked at $t_1$, but free at $t_2$. AMR2 naturally plans a smooth trailing trajectory without stopping or deviating into side shelves.

##### Scenario 2: Resolving Potential Head-on Collision in Open Highway
- **Setup**: AMR1 (heading East) and AMR2 (heading West) are on a collision course along a 3-lane open cross-aisle.
- **Planning**: Both AMRs detect the space-time conflict. AMR1 has priority based on resolvability/timestamp. AMR2 detects edge and vertex conflicts at $t = 3, 4, 5$.
- **Execution**: AMR2's CO-WHCA* search shifts its trajectory one cell laterally into the adjacent free lane, executing a smooth lateral lane change and bypassing AMR1 with 1.5 m separation.

##### Scenario 3: Boxed-In Aisle Exit (Anti-Deadlock Priority Inversion)
- **Setup**: AMR3 is leaving an aisle with a wall 0.8 m behind it ($d_{\text{rear}} = 0.8\text{ m} < 2.5\text{ m}$). AMR2 approaches the aisle junction from the open main cross-aisle ($d_{\text{rear}} = 8.0\text{ m}$, $N_{\text{lateral}} = 3$).
- **Planning**: Static priority would force lower-priority AMR3 to yield and reverse. Under CO-WHCA*, AMR3's resolvability drops to $-670.0$, elevating its priority to 150. AMR2's resolvability is $+89.0$ (Priority 100).
- **Execution**: Priority inverts. AMR2 yields and pauses at the cross-aisle entrance, allowing AMR3 to exit cleanly into open space before AMR2 proceeds.

---

### 5.3 Single-Lane Corridor Mutual Exclusion (`corridor_mutex_node.py`)

#### A. Problem Definition & Protected Resources
Warehouse storage aisles (1.1554 m wide) cannot accommodate two AMRs simultaneously. A formal distributed mutual exclusion mechanism is required.

#### B. Ricart–Agrawala Algorithm with Lamport Logical Clocks
1. **Logical Clock**: Each AMR maintains an integer clock $C_i$, incremented on every event and synchronized on receive: $C_i = \max(C_i, C_{\text{msg}}) + 1$.
2. **Request Phase**: When an AMR approaches an armed narrow aisle ($< 2.0\text{ m}$ to entrance):
   - Generates unique `request_id = uuid4()`.
   - Broadcasts `CorridorProtocol(event=REQUEST, corridor_id, lamport_time=C_i)`.
3. **Grant Evaluation (By Peer AMRs)**:
   Upon receiving a `REQUEST` from peer $j$, AMR $i$ evaluates:
   - If AMR $i$ does NOT claim the corridor $\rightarrow$ sends `GRANT` immediately.
   - If AMR $i$ claims the corridor but has NOT yet entered AND $(C_j, j) < (C_i, i)$ (peer has strict precedence) $\rightarrow$ sends `GRANT` immediately.
   - Otherwise $\rightarrow$ defers the grant, adding $(j, \text{request\_id})$ to local `deferred` queue.
4. **Entry Commitment (`ENTER`)**:
   AMR $i$ is permitted to enter **ONLY IF**:
   - Received `GRANT` from 100% of active healthy peers.
   - Local Safety Supervisor confirms physical clearance (`entrance_clear == True`).
   - Broadcasts `CorridorProtocol(event=ENTER)`.
   - Sets `corridor_protected = True` (owns right-of-way).
5. **Exit & Resource Release (`EXIT`)**:
   - When the AMR physically exits the corridor cells and throat sweep area, it broadcasts `CorridorProtocol(event=EXIT)`.
   - Automatically flushes all deferred grants, sending `GRANT` to waiting peers.

#### C. Safety Guards & Timeout Deadlock Prevention
- **Approach Speed Cap**: In the approach zone before receiving grants, speed is capped to $0.40\text{ m/s}$. If unpermitted or communication is degraded, speed cap = $0.0\text{ m/s}$.
- **Unentered Token Timeout**: If an AMR receives full grants but fails to physically enter within $10.0\text{ s}$ (e.g. stalled or replanned away), it automatically emits `CANCEL`, releasing the token.
- **Abandoned Route Cancellation**: If a rolling WHCA* replan routes the AMR away from an armed corridor, the request is cancelled immediately.

#### D. Concrete Scenario Walkthroughs

##### Scenario 1: Contention at Narrow Aisle Entrance
- **Setup**: AMR1 (at North entrance) and AMR2 (at South entrance) simultaneously request narrow aisle `NC-WEST-01`.
  - AMR1 clock = 42.
  - AMR2 clock = 45.
- **Evaluation**:
  - AMR2 receives AMR1's request $(42, \text{AMR1}) < (45, \text{AMR2})$. AMR2 immediately sends `GRANT` to AMR1.
  - AMR1 receives AMR2's request $(45, \text{AMR2}) > (42, \text{AMR1})$. AMR1 defers granting AMR2.
- **Result**: AMR1 receives full grants, confirms `entrance_clear`, broadcasts `ENTER`, and proceeds through the aisle. AMR2 holds outside the entrance with `corridor_motion_allowed = False` and speed cap = 0.0 m/s. Once AMR1 exits, AMR1 emits `EXIT` and sends the deferred `GRANT` to AMR2, which then enters.

---

### 5.4 Path Follower, Kinematic Gating & Anti-Deadlock Recovery (`path_follower_node.py`)

#### A. Lookahead Waypoint Tracking & Heading Alignment
- **Lookahead Index**: Tracks the nearest waypoint $+ 1$ on the WHCA* route.
- **In-Place Rotation Gating**:
  $$\Delta \theta = \text{atan2}(\sin(\theta_{\text{target}} - \theta_{\text{AMR}}), \cos(\theta_{\text{target}} - \theta_{\text{AMR}}))$$
  $$\text{If } |\Delta \theta| \ge \text{turn\_in\_place\_threshold } (0.40\text{ rad} \approx 23^\circ): \quad v_x = 0.0, \quad \omega_z = \text{clamp}(2.0 \Delta \theta, -1.2, 1.2)$$
  $$\text{If } |\Delta \theta| < 0.40\text{ rad}: \quad v_x = v_{\text{limit}} \times \max(0.0, \cos(\Delta \theta)), \quad \omega_z = \text{clamp}(2.0 \Delta \theta, -1.2, 1.2)$$
  *Rationale*: Forcing differential-drive AMRs to pivot in place before translating prevents corner cutting and side-shelf clipping during 90° turns.

#### B. Sub-Cell Centred Waypoint Overrides
Discrete 0.5 m grid cells cannot represent 1.1554 m aisle centrelines exactly. `lane_waypoint_overrides()` snaps waypoints in narrow aisles to the exact physical centreline:
$$y_{\text{waypoint}} = \frac{y_{\text{shelf\_lower}} + y_{\text{shelf\_upper}}}{2}$$
At the exact aisle centre, a 0.56 m footprint has a nominal 0.2977 m clearance on either side.

#### C. Stall Detection & Reverse Retreat Recovery
When unforeseen dynamic encounters or symmetric head-on standoffs occur:
1. **Stall Condition**: Attempting forward motion ($v_x > 0.05\text{ m/s}$), but measured speed $< 0.05\text{ m/s}$ for $\ge 2.5\text{ s}$, with a peer detected within $3.0\text{ m}$.
2. **Right-of-Way & Symmetry Breaking Hierarchy**:
   - **Protected Corridor Override**: If an AMR is inside a protected corridor (`corridor_protected == True`), it holds absolute right-of-way to exit into the cross-aisle. Outside waiting peers must never force it to retreat.
   - **Open Space Deterministic ID**: In open space, the AMR with lower robot ID yields (`recovery_yield_priority`).
3. **Recovery State Machine**:
   - `IDLE`: Normal operation.
   - `VERIFY`: Verifies rear clearance (`reverse_clearance_m > 2.5m`) via LiDAR for 0.5s.
   - `REVERSING`: Commands $-0.20\text{ m/s}$ with a 2.0 m target. It can stand down early after at least 1.0 m if every fresh tracked peer is at least 2.5 m away.
   - `STAND_DOWN`: Stops ($v=0, \omega=0$) and waits up to $8.0\text{ s}$ until the forward peer clears the front sector ($> 3.2\text{ m}$ distance or passes by).
   - Route reset: Clears `self.route = None`, prompting WHCA* to compute a fresh, unblocked trajectory.

---

### 5.5 Reciprocal Collision Avoidance: ORCA Node (`orca_node.py`, `algorithms.py`)

#### A. 2D Closest Point of Approach (CPA)
For every tracked peer $j$:
$$\mathbf{p}_{\text{rel}} = \mathbf{p}_j - \mathbf{p}_i, \quad \mathbf{v}_{\text{rel}} = \mathbf{v}_j - \mathbf{v}_i$$
$$\text{closing\_rate} = -(\mathbf{p}_{\text{rel}} \cdot \mathbf{v}_{\text{rel}})$$
If closing rate $> 0$:
$$t_{\text{cpa}} = \frac{\text{closing\_rate}}{\|\mathbf{v}_{\text{rel}}\|^2}, \quad t^* = \max(0.0, \min(t_{\text{cpa}}, \tau)) \quad (\tau = 1.5\text{ s})$$
$$\mathbf{d}_{\text{min}} = \|\mathbf{p}_{\text{rel}} + t^* \mathbf{v}_{\text{rel}}\|$$

#### B. Uncertainty Inflation & Priority-Aware Yielding

`orca_node.py` passes the configured robot radius (default 0.35 m) and a peer inflation of `2 * sqrt(max(covariance_trace, 0))` to `avoidance_velocity()`. The function checks the projected separation against twice the sum of the configured radius and peer inflation. A moving robot takes the full adjustment for a stationary peer. Moving peers with equal priority split the adjustment 50/50. For unequal priorities, the lower-priority robot takes the full adjustment and the higher-priority robot holds its preferred velocity in that encounter. The local safety supervisor still evaluates the resulting command.

---

### 5.6 Local Safety Supervisor (`safety_supervisor_node.py`)

#### A. Directional LiDAR Sector Evaluation
- **LiDAR Yaw Offset**: Accommodates TurtleBot 4 LiDAR mounting yaw ($+\pi/2\text{ rad}$ relative to `base_link`).
- **Directional cone**: Evaluates scan returns in a 30° half-angle sector centered on the commanded direction of travel, forward or reverse, after applying the LiDAR yaw offset.

#### B. Dynamic Braking Envelope
$$d_{\text{braking}} = \frac{v_{\text{measured}}^2}{2 a_{\text{decel}}} + d_{\text{margin}} \quad (a_{\text{decel}} = 0.8\text{ m/s}^2, d_{\text{margin}} = 0.25\text{ m}\text{ as node defaults})$$
$$v_{\text{safe}} = \sqrt{2 a_{\text{decel}} \max(0.0, d_{\text{clearance}} - d_{\text{margin}})}$$

`fleet.launch.py` supplies simulation overrides of 60.0 m/s² deceleration and a 0.10 m margin to the consolidated robot process. Check the running node parameters when comparing profiles. These launch values describe simulation tuning.

#### C. Decision States
1. **`STOP` ($v=0, \omega=0$)**: Triggered immediately if:
   - E-Stop active (`emergency_stop == True`).
   - Localization stale ($> 1.2\text{ s}$).
   - LaserScan stale ($> 1.2\text{ s}$).
   - Non-finite velocity commanded ($\text{NaN}/\text{Inf}$).
   - Measured clearance $d_{\text{clearance}} \le d_{\text{braking}}$.
2. **`SLOW`**: If $v_{\text{requested}} > v_{\text{safe}}$, velocity is smoothly clamped to $v_{\text{safe}}$.
3. **`CLEAR`**: Full candidate velocity is approved.

---

### 5.7 Docking & Project Battery Dynamics (`charging_pad_node.py`, `docking_coordinator_node.py`)

#### A. Replicated Dock Arbitration (`DockLeaseTable`)
- AMRs arbitrate charging pads via `/fleet/dock_protocol` using Lamport timestamps `(lamport_time, robot_id, request_id)`.
- Winning AMRs hold a renewable 4.0-second lease on the target dock.

#### B. Precision Dock Alignment & Hardware Anchor Reset
- AMR approaches the designated dock anchor at $\le 0.15\text{ m/s}$.
- Alignment criteria: $x \in [-0.42, 0.05]\text{ m}$, lateral error $\le 0.18\text{ m}$, heading error $\le 0.35\text{ rad}$, speed $\le 0.03\text{ m/s}$ for $\ge 2.0\text{ s}$.
- On verified contact (`DockProtocol.CONFIRMED`), `localization_node` executes `map_transform_for_anchor()`, mathematically resetting its odometry-to-map origin to eliminate accumulated wheel drift.

#### C. Battery Simulation
- Charge rate: $+10.0\%$ per minute while docked.
- Discharge rate: $-1.5\%$ per minute while moving; $-0.2\%$ per minute while idle.
- Low battery threshold ($20.0\%$): Triggers `docking/need_dock`, commanding the AMR to seek a charging pad upon completing its current delivery.

---

## 6. Comprehensive Problem Scenarios & Edge-Case Handling Matrix

| Edge Case / Problem Scenario | Root Cause | System Layer Responsible | Algorithmic Resolution Strategy |
|---|---|---|---|
| **Head-on encounter in narrow single-lane aisle** | Two AMRs attempting simultaneous transit in a 1.1554 m wide aisle. | `corridor_mutex_node.py` | Strict Ricart–Agrawala mutual exclusion with Lamport timestamp ordering. Lower $(C_i, i)$ wins exclusive access; the contending AMR holds outside the entrance with speed cap = 0.0 m/s. |
| **Symmetric stall / face-off in open cross-aisle** | Both AMRs stop in front of each other; ORCA velocities cancel out. | `path_follower_node.py` | 2.5s stall detector triggers. The recovery policy chooses a yielder, checks rear clearance, then requests a retreat at 0.20 m/s with a 2.0 m target and an early stop when clearance permits. Stand-down precedes replanning. |
| **AMR exiting corridor vs peer waiting outside** | AMR inside aisle meets AMR waiting at aisle mouth. | `algorithms.py`, `path_follower_node.py` | `recovery_yield_priority` gives absolute right-of-way to the AMR inside the protected corridor. The outside waiting peer yields and retreats if stalled. |
| **Concave shelf dead-end entrapment** | Rolling horizon planner getting stuck in local minima around shelf rows. | `algorithms.py` (`whca_star`) | Reverse-BFS obstacle-aware Dijkstra heuristic precomputes true topological grid distance from goal, guiding WHCA* around shelf rows without cul-de-sac oscillations. |
| **Shelf edge clipping during 90° turns** | Differential drive translating before completing orientation alignment. | `path_follower_node.py` | In-place rotation gate ($|\Delta \theta| \ge 0.40\text{ rad}$) clamps linear velocity to $0.0\text{ m/s}$ until heading aligns within $23^\circ$ of waypoint. |
| **DDS graph packet drop during task auction** | DDS participant discovery delay dropping broadcast packets. | `cbba_node.py` | Dual-path transport: broadcast typed topic + direct JSON string inboxes (`/{rid}/consensus_inbox`). 2.0s settling window + 100% unanimous CLAIM quorum verification. |
| **Bidding instability from robot motion** | AMR moving while bidding changes travel distance mid-auction. | `algorithms.py` (`freeze_auction_value`) | Freezes initial calculated bid per task per auction epoch; prevents moving poses from altering bids and breaking quorum. |
| **False emergency stops beside shelves** | LiDAR returns from adjacent shelves in 1.15 m aisles triggering stop envelope. | `safety_supervisor_node.py` | Directional 30° half-angle forward sector filtering evaluates only obstacles directly in the path of travel; ignores side/rear shelf returns. |
| **LiDAR returns of moving peers blocking map** | Dynamic AMR LiDAR returns registered as static map obstacles. | `blockage_detector_node.py`, `algorithms.py` | `filter_unexpected_blockages` strips static shelf geometry, dock anchors, and peer robot halos ($2\text{ cell}$ Chebyshev radius) from blockage observations. |
| **Quantization error snapping start into shelf** | Continuous pose rounding into an adjacent occupied grid cell. | `algorithms.py` (`whca_star`) | Start-cell snapping automatically searches cardinal neighbours and snaps the search origin to the nearest free cell. |
| **Accumulated wheel odometry drift** | Wheel slip or integration error over long operating cycles. | `localization_node.py`, `charging_pad_node.py` | Hardware anchor reset upon confirmed dock contact (`DockProtocol.CONFIRMED`) mathematically recalibrates map frame origin. |
| **Communication degradation / peer packet loss** | Wireless packet drop or high network latency. | `peer_tracker_node.py`, `corridor_mutex_node.py` | Kalman filter covariance trace grows with elapsed time; ORCA inflates effective collision radius; corridor mutex enforces conservative 0.0 m/s approach stops. |

---

## 7. Diagnostic & Verification Tooling

### 7.1 Desktop data collection and telemetry

From the SIH repository root, use the runner's `--runs`, `--tasks`, and `--speed` options to choose the run count, completed-task target per run, and tracking speed:

```bash
python3 scripts/run_mac_vm_data_collection.py --runs 2 --tasks 20 --speed 0.46
```

On the Mac VM, add `--compare` to run the baseline batch followed by the ML scoring batch with matching seeds, per-run task targets, and launch settings. The task generator draws matching task parameters by seed, while dispatch timing depends on how each fleet executes its work.

```bash
python3 scripts/run_mac_vm_data_collection.py --compare --runs 6 --tasks 25 --timeout 14400
```

In comparison mode, `--runs` is per batch. Run index `N` uses `--seed + N`, starting with index 1. The example runs twelve cycles in total and caps each at four wall-clock hours. Both interfaces can be enabled independently, and `--dds` selects Cyclone DDS.

Scoring mode compares a fresh forecast with the nominal two-leg travel time plus the planned pickup and dropoff dwells. Positive predicted delay can add up to 10% of nominal travel time, capped at 30 simulation seconds, before the existing priority discount. A missing forecast, unknown dwell, or an adjustment that crosses the busy-bid threshold leaves the original score. The current ETA model uses live feature proxies and this scoring mode is experimental.

Run logs normally go under `~/amr_ws/log/sih_data_collection/`. The batch and run directories end in `deterministic_baseline`, `ml_shadow`, or `ml_scoring`. Paired batches share a timestamp and log a `comparison_id`. In scoring mode, `eta_bid_freeze` records show whether a forecast changed the bid, the baseline score, and any fallback reason. The runner checks `SIH_DATA_LOG_DIR` first and also supports the legacy `AMR_WS_LOG_DIR` setting.

| File | What to inspect |
|---|---|
| `launcher.log` | Server startup, per-robot bring-up, pose checks, and GUI messages. |
| `run_events.jsonl` | Collection mode and actual random seed, timestamped startup, selected middleware, readiness gates, and exit status. |
| `fleet_telemetry.jsonl` | Run manifest with mode, seed, and optional comparison ID. Includes task execution, robot state, recovery, and safety events. For RTF, compare changes in simulation `logged_at` with host `wall_logged_at` in the same event stream. |
| `eta_bid_freeze` records | Use `competitive=true` for the denominator, `eta_ready` for a fresh forecast, and `eta_applied` for a changed wire score. `baseline_bid_score`, `bid_score`, `applied_delay_s`, and `eta_scoring_reason` explain scoring and fallback. |
| `kinematic_carrier.log` | Gazebo pose request success, latency, and dispatch rate. The configured 50 Hz integration timer and actual Gazebo pose delivery rate are separate measurements. |

For comparisons, verify both runs reached the same completion target and pair by actual seed and settings. A launcher exit status of 130 can follow normal teardown after the target or an interruption. Use the unique `task_execution` records with phase 4 for the completion count. Lean telemetry suppresses repeated `task_consensus` events with the same sender, task, winner, epoch, and event type, even when a score was recomputed. Cross-check `eta_bid_freeze` with the unanimous commit in `fleet.log` when auditing winning scores. Task-start ETA error in `eta_outcome` is a separate measurement from bid-time coverage.

### 7.2 Ground-truth pose verification

`scripts/verify_gazebo_pose.py` checks a live Gazebo model against a configured dock pose. For robot 1 with the pose file used in the verified ARM64 run:

```bash
python3 scripts/verify_gazebo_pose.py --robot robot_1 --expected-x -5.25 --expected-y -29.55 --expected-yaw 1.5708
```

Use the values from the active pose file when the spawn layout changes. The fleet launcher runs these pose checks automatically.

### 7.3 Discrete regression tests

From the SIH repository root, source the Jazzy underlay and the workspace overlay, then run the two discrete regression files:

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/local_setup.bash
python3 -m pytest -q src/sih_amr_fleet/test/test_algorithms.py \
  src/sih_amr_fleet/test/test_kinematic_carrier.py \
  -k 'not test_inter_run_cooldown_argument_parsing'
```

The ARM64 migration check recorded 123 passing tests with one deselected test that invokes the data-collection scripts in help mode. The separate VMware runner change was verified by checking its launch environment in isolation.
