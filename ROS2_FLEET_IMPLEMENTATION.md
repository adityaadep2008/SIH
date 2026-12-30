# ROS 2 fleet implementation

This repository supplies the ROS 2 Jazzy fleet overlay. Gazebo Harmonic loads the custom SDF and its assets from the separate `warehouse_world_custom` companion. The [current implementation guide](CURRENT_IMPLEMENTATION_GUIDE.md) covers the default ARM64 VMware run and the operator workflow.

## Control path

```text
Gazebo /odom + /scan
  -> localization + local costmap + blockage detector
  -> peer tracker + CBBA + WHCA* + reservation manager + corridor mutex
  -> path follower -> reciprocal velocity avoidance -> Safety Supervisor
  -> /robot_N/cmd_vel -> 50 Hz kinematic carrier
  -> Gazebo pose updates + ROS odometry; Gazebo provides LiDAR
```

The dashboard bridge only publishes `/fleet/dashboard_telemetry`; it has no command, service, or action that can control a robot.

## Packages

| Package | Purpose |
|---|---|
| `sih_amr_interfaces` | Stable ROS message contracts for fleet state, tasks, reservations, corridor protocol, safety, and telemetry events. |
| `sih_amr_fleet` | Python `rclpy` nodes, launch file, a small deterministic grid map, task scenario, and pure algorithm tests. |

## Nodes per robot

| Node | Inputs | Outputs |
|---|---|---|
| `localization_node` | `odom` | `state`, `/fleet/robot_state` |
| `local_costmap_node` | `scan` | `local_costmap`, `nearest_obstacle_m` |
| `blockage_detector_node` | `state`, `local_costmap` | `/fleet/blockage_observation` |
| `peer_tracker_node` | `/fleet/robot_state` | `peer_tracks` |
| `health_node` | `peer_tracks`, `/fleet/safety_state` | `/fleet/health` |
| `charging_pad_node` | `odom` | `charging/is_docked`, `charging/battery_percent`, `charging/battery_state` |
| `cbba_node` | task announcements, consensus, state | task consensus, `task_assignment` |
| `whca_planner_node` | state, assignment, intents, blockages | `planned_route` |
| `reservation_manager_node` | `planned_route` | `/fleet/trajectory_intent` |
| `corridor_mutex_node` | corridor protocol, health, local clearance | corridor protocol, `corridor_motion_allowed` |
| `path_follower_node` | state, route, corridor permission | `cmd_vel_desired` |
| `orca_node` | desired velocity, peer tracks | `cmd_vel_candidate` |
| `safety_supervisor_node` | scan, state, candidate velocity, E-stop | `/fleet/safety_state`, `entrance_clear`, `cmd_vel` |

`task_scenario_node` publishes reproducible task arrivals only. It is not a fleet manager. `dashboard_bridge_node` is read-only telemetry only.

## Fleet-level message rules

All coordination messages include `robot_id`, a boot-time random `session_id`, monotonically increasing `sequence_no`, `sent_at`, and `valid_until`. Receivers reject expired data and out-of-order state from the same session. A changed session is treated as a new boot instance.

| Topic | QoS | Safety/consistency rule |
|---|---|---|
| `/fleet/robot_state` | reliable current state; local `state` is best-effort latest-only | Fresh state only; tracker grows uncertainty after loss. |
| `/fleet/trajectory_intent` | reliable, bounded, transient-local | Replaced on `plan_id`; expires quickly. |
| `/fleet/corridor_protocol` | reliable, bounded | REQUEST/GRANT/DEFER/ENTER/EXIT events are not state inference. |
| `/fleet/task_consensus` | reliable, bounded | Assignment epoch + owner session + lease reject stale ownership. |
| `/fleet/blockage_observation` | reliable, bounded | Sensor-derived only; expires unless re-observed. |
| `/fleet/health` | reliable low-rate | Used for active participants; not physical occupancy proof. |

## Build in the Ubuntu VM

Place the checkout and the `warehouse_world_custom` resource directory side by side in `~/amr_ws/src`. Then:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select sih_amr_interfaces sih_amr_fleet
source install/setup.bash
python3 -m pytest src/SIH/src/sih_amr_fleet/test/test_algorithms.py
```

## Managed fleet launch

The normal collector starts Gazebo, the clock bridge and carrier, spawns four robots by default, verifies interfaces and dock poses, then starts `fleet.launch.py`. Launching that ROS file directly assumes the simulator and robot interfaces already exist. Use the managed launcher for collection and the standalone world command for geometry inspection.

```bash
python3 ~/amr_ws/src/SIH/scripts/run_mac_vm_data_collection.py --runs 2 --tasks 25
```

The default collector uses Zenoh, domain 11 for its first run, and the deterministic task allocation policy. Match the printed middleware and domain when inspecting topics. For Cyclone DDS use `--dds`. The frontend and Gazebo GUI use `--frontend` and `--gui` respectively.

The fleet uses the warehouse's packaged operational map, dock geometry, and calibrated local start poses. The charging node estimates its project-owned battery state from docking alignment, a stationary interval, and fresh odometry. Its ROS output is `/robot_N/charging/battery_state`; the TurtleBot simulator battery topic has a separate source.

## ETA experiment and control boundaries

With `--ml-shadow`, forecasts and bid-freeze observations appear in fleet telemetry while bids keep deterministic scores. With `-ml`, the optional worker can add a bounded delay term to a fresh competitive CBBA bid. The deterministic default disables the ETA worker. CBBA still requires all participants to agree on the owner, session, bid, and epoch before assigning a task.

The ETA worker participates only in task scoring. WHCA* uses time-space reservations, the corridor mutex retains physical occupancy and guarded release, ORCA proposes the reciprocal avoidance velocity, and the local Safety Supervisor remains the final command authority. See the [ETA rollout plan](ML_ETA_CORRECTION_PLAN.md) for the model and telemetry contract.
