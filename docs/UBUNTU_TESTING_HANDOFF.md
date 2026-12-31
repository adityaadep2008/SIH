# SIH testing handoff for dual-boot Ubuntu

The dual-boot AMD64 machine is the next platform for long collection runs. The December 30–31 data came from the ARM64 VMware guest. Keep the platform in the run notes and make fresh matched comparisons on the dual-boot machine. Report simulated makespan and wall time separately so platform speed does not get mixed into the impact of the bidding policy.

## Bring up the native workspace

1. Open the existing SIH checkout in the Ubuntu ROS workspace, usually `~/amr_ws/src/SIH`. Check for local changes with `git status --short --branch`, then fast-forward `main` from your configured origin. The repository is [adityaadep2008/SIH](https://github.com/adityaadep2008/SIH).
2. Check the local ROS 2 Jazzy, Gazebo Harmonic, ROS–Gazebo bridge, and Zenoh installation. The current headless runner uses Ogre2 and the kinematic LiDAR carrier. Build the overlay natively on this machine. Keep the existing robot dock calibration at `~/.config/sih_amr_poses.env`. A new workspace can use `scripts/sih_amr_poses.env.example`.
3. The companion world directory is `~/amr_ws/src/warehouse_world_custom`. Its active file is `worlds/small_warehouse/warehouse_clean.sdf`. Compare the installed world against the handoff copy before a benchmark. Use the bundled world ZIP if needed and preserve the neighboring `models/` directory. A world in another location can be selected through `WAREHOUSE_DIR`.

```bash
cd ~/amr_ws/src/SIH
git status --short --branch
git pull --ff-only origin main

source /opt/ros/jazzy/setup.bash
cd ~/amr_ws
colcon build --symlink-install --packages-select sih_amr_interfaces sih_amr_fleet
source install/setup.bash
cd src/SIH
python3 scripts/run_desktop_data_collection.py --help
```

### Set up the ETA worker locally

The baseline works without a model environment. For `--ml-shadow` and `-ml`, copy the bundled `ml-handoff/` directory to `~/amr_ws/migration/ml-handoff/` or set `SIH_ETA_MODEL_DIR` to its extracted path. It contains the teammate's `final_eta_pipeline.pkl`, `inference.py`, metadata, and package pins. Use the verified handoff artifact. Its SHA-256 is `1d06c58e9a3e2d2eb10a77300f24d09f3ca877d5b638b32418bf14643d3df087`.

Create a native Python 3.12 environment for the worker. The defaults below match the collector. If an existing worker environment is already installed on the desktop, verify its package versions and model before reusing it.

```bash
python3.12 -m venv ~/.local/share/sih-eta/venv
~/.local/share/sih-eta/venv/bin/python -m pip install \
  -r ~/amr_ws/migration/ml-handoff/requirements.txt
```

`SIH_ETA_PYTHON` overrides the worker interpreter. Keep these packages in the worker environment so the ROS overlay continues to use its native Jazzy Python dependencies.

## Collection modes and controls

| CLI | Log mode | Task allocation |
| --- | --- | --- |
| Omit the mode flag | `deterministic_baseline` | Original CBBA scoring with ETA inference off. |
| `--ml-shadow` | `ml_shadow` | Original CBBA scoring with task-start and pre-bid ETA telemetry. |
| `-ml` or `--ml` | `ml_scoring` | A fresh, valid forecast can add a positive delay term to a new competitive bid before the existing priority discount. |
| `--compare` in the Mac VMware wrapper | `deterministic_baseline`, then `ml_scoring` | Runs both batches using the same seed list and settings. `--runs` applies to each batch. |

The deployed scoring experiment subtracts nominal two-leg travel time plus planned dwell from the forecast. The positive residual is capped at 10% of nominal travel time or 30 simulation seconds, whichever is lower. A missing, stale, or invalid forecast, unknown dwell, or an adjustment crossing the wire-format busy-bid threshold uses the original bid. Retransmissions use the already frozen score. WHCA*, corridor locking, ORCA, and the safety supervisor retain control over planning and motion.

Both runners default to four AMRs, 0.46 m/s, Zenoh, one 12-task run, and the dashboard and Gazebo GUI off. `--frontend [DIRECTORY]` starts the dashboard, `--gui` opens Gazebo, `--dds` selects Cyclone DDS, and `--rtf FACTOR` caps simulator speed. Keep the same launch settings when comparing modes. `--seed` is the base seed and the first run uses base seed plus one.

Use `run_desktop_data_collection.py` for the native Ubuntu desktop. The Mac VMware wrapper shares its collection code and sets `SIH_NVIDIA_OFFLOAD=0`. On a desktop that uses its system driver, the same environment setting is available with the desktop script. Use the separate desktop commands below to retain the desktop graphics setup.

## Current testing procedure

Start with a small default-mode smoke run to confirm the dock and interface gates. Run shadow next to confirm the model loads and supplies forecasts. Then collect matched runs on fresh seed blocks. For example, these commands run seeds 2001–2006 in every mode:

```bash
python3 scripts/run_desktop_data_collection.py --runs 1 --tasks 5
python3 scripts/run_desktop_data_collection.py --ml-shadow --runs 1 --tasks 5

python3 scripts/run_desktop_data_collection.py --seed 2000 --runs 6 --tasks 25 --timeout 14400
python3 scripts/run_desktop_data_collection.py --ml-shadow --seed 2000 --runs 6 --tasks 25 --timeout 14400
python3 scripts/run_desktop_data_collection.py -ml --seed 2000 --runs 6 --tasks 25 --timeout 14400
```

For more blocks, vary which mode goes first and use the same seeds within each block. Record host, world/profile, seed, task target, and mode for each attempt. Keep interrupted starts and incomplete runs in the audit. Separate startup reliability from throughput after bring-up.

### Confidence-gated bidding is the next experiment

The current ETA model returns a prediction and a fixed 33.794-second empirical margin. In the two matched VM batches every one of the 179 fresh competitive forecasts carried that same margin. Across 75 matched winning bids, only one actual result fell inside its interval. The implemented ML mode checks eligibility and freshness, so a confidence threshold is a separate feature to develop.

Use the native shadow runs to collect more bid-time snapshots and completed outcomes across seeds. Fit and validate a signal that varies by prediction, such as the likelihood that the forecast beats the paired deterministic travel-plus-dwell estimate on error. Use only information available at bid freeze, tune any threshold on separate seeds, and report both accuracy and how many bids would use ML. Keep entire seeds together in the split. Shadow data supply completed durations for the actual winners. Evaluate the gated policy with a new matched fleet comparison to measure whether changing awards improves outcomes.

## What the VMware data show

The bundle contains the complete December 30 comparisons, the initial scoring pilot and its earlier interrupted comparison attempt, and the available December 31 shadow logs. The primary matched batches are `compare_20261230_183417_962573` (25-task target, one matched seed because two verifiers aborted at startup) and `compare_20261230_205800_003552` (20-task target, two matched seeds).

- Across the three observed 20-task windows, ML scoring took 10.2% longer in simulation and 28.0% longer in wall time. Seed 1001 appears twice and seed 1002 once. The earlier full 25-task pair alone was 0.9% slower in simulation and 10.2% slower in wall time with ML.
- Task-start model MAE was 288 simulation seconds versus 365 for the paired distance/speed estimate across 83 valid attempts. Bid-time model MAE was 313 versus 307 seconds for nominal travel plus planned dwell across 75 matched winners. Those results cover different prediction points and references.
- In scoring runs, 179 of 233 new competitive bids had a fresh forecast, and 107 scores changed. Compare actual policy performance using matched completion counts, simulated makespan, wall time, recoveries, and startup failures alongside ETA error.
- The older pose failures were native verifier aborts after successful measurements. The updated verifier retries SIGABRT once in a fresh process and requires a clean exit with a matching pose. Check `launcher.log` for the retry diagnostic. Real mismatches, measurement timeouts, and callback drain timeouts fail verification.

These are pilot results across two unique matched seeds. Use more distinct seeds and repeat stable settings on the desktop before choosing a threshold or adopting the ML policy.

## Read and preserve run logs

The default root is `~/amr_ws/log/sih_data_collection/`. `SIH_DATA_LOG_DIR` overrides it. The run directory suffix and `run_events.jsonl` identify the collection mode and actual seed. `fleet_telemetry.jsonl` records the run manifest, task execution, inference, and bidding evidence. `fleet.log` contains consensus commits and executor completions. Keep the complete directory, including `launcher.log`, `kinematic_carrier.log`, and per-robot logs.

- Count unique task IDs with `task_execution.phase == 4`. Check `fleet.log` when the final completion is missing from JSONL. Launcher exit status 130 can follow a completed run or an interruption.
- Measure simulated makespan from the first task announcement to the target completion. Measure wall time from invocation to the same completion. Calculate real-time factor using the change in simulation time divided by the change in wall time.
- In `eta_bid_freeze`, use `competitive=true` for the denominator, `eta_ready` for forecast coverage, and `eta_applied` for a changed bid score. Use `eta_scoring_reason` to label fallback and `eta_outcome` for matched completed ETA error.
- Use `analysis/vm_comparisons/OVERVIEW.md` in the transfer ZIP for the matched VM results, feature limitations, and CSV index. A shadow file set that was captured during a run is identified in the archive inventory. Use its captured data for coverage diagnostics.

See the [current implementation guide](../CURRENT_IMPLEMENTATION_GUIDE.md), [ETA integration notes](../ML_ETA_INTEGRATION_PLAN.md), and [ETA correction plan](../ML_ETA_CORRECTION_PLAN.md) for implementation and provenance.
