# Integrating the SIH fleet ETA model

## Decision

Integrate ETA as an **optional, read-only prediction** for the dashboard and telemetry. First reproduce the supplied model offline, then train a model on features that are available when the fleet requests an ETA. Ship the new model in shadow mode before displaying its output. The release in this plan leaves task assignment, route selection, motion, and safety commands under the existing fleet controllers.

The existing [ML and DL plan](ML_DL_Dataset_and_Start_Plan.md) describes the research goals. The [current implementation guide](CURRENT_IMPLEMENTATION_GUIDE.md) describes the fleet and the ARM64 runtime.

## Initial baseline implementation

The desktop runner enables the original `final_v1` model for ETA observation. Launch with the usual command:

```bash
SIH_NVIDIA_OFFLOAD=0 python3 ~/amr_ws/src/SIH/scripts/run_desktop_data_collection.py --gui
```

The usual run directory contains `fleet_telemetry.jsonl`. It records `eta_prediction`, `eta_outcome`, and `eta_run_summary`. The terminal dashboard shows cumulative model MAE as completed attempts are scored. Each prediction records the feature version and values, the model or baseline source, and the empirical bounds when the model returns a valid result. Completed outcomes record the actual simulation duration and signed and absolute error. The summary separates model results and baseline results and reports interval coverage. Use `SIH_ETA_ENABLED=false` to switch off ETA observation.

The implemented `final_v1_live_proxy_1` adapter gives the fitted model the original five fields. Its distance is the exporter's static pickup-to-dropoff geometry approximation. Its two traffic inputs use corridor messages received in the 10 simulation seconds preceding start. These proxies have different distributions from the completed-task training aggregates. The baseline uses the same static pickup-to-dropoff distance divided by configured speed. Treat both as initial comparisons against the full task duration. Compare model and baseline on the same completed attempts using `baseline_mae_on_model_scored_s`.

On offline replay of `run_1798197723`, 11 of 12 completed tasks yielded model estimates with 264.2 simulated seconds MAE. One task used the baseline after the model returned an invalid duration. The model underestimated all 11 scored tasks, and one actual duration fell inside the supplied empirical bounds. This is retrospective replay from the recorder's timestamps. A new live run will measure the deployed pipeline with source stamps.

The isolated worker uses `~/.local/share/sih-eta/venv/bin/python` and the verified files under `~/amr_ws/migration/ml-handoff/`. The optional overrides are `SIH_ETA_PYTHON` and `SIH_ETA_MODEL_DIR`. The sections below retain the plan for retraining and evaluating a model using point-in-time features.

## What arrived

The five handoff files were extracted from `~/Archive 2.zip` into `~/amr_ws/migration/ml-handoff/`. The archive also contains macOS metadata entries.

| File | Contents and implication |
|---|---|
| `final_eta_pipeline.pkl` | A joblib artifact described as a fitted scikit-learn preprocessing pipeline plus a LightGBM regressor. SHA-256 `1d06c58e9a3e2d2eb10a77300f24d09f3ca877d5b638b32418bf14643d3df087`. |
| `model_metadata.json` | Model version `final_v1`, five ordered features, one-hot categories with unknown-category handling, 12,898 training and 3,204 test observations, and reported metrics. |
| `inference.py` | Validates a feature dictionary and returns ETA and a fixed empirical error margin. It loads the pickle during import. Its validation covers field names, types, and finite inputs. The deployment adapter also needs range, category, provenance, and output checks. |
| `requirements.txt` | Pins NumPy 2.4.4, pandas 3.0.2, scikit-learn 1.8.0, LightGBM 4.7.0, and joblib 1.5.3. SciPy and other transitive versions are absent. |
| `README.md` | Describes the feature contract, model usage, reported evaluation, and the unresolved timing of the congestion features. No training code, data digest, split manifest, or golden predictions are included. |

Reported results are **17.03 s MAE**, **62.91 s RMSE**, **45.84 s P95 absolute error**, and **0.9646 R²** on a partition previously used for diagnostics. The reported ±33.79 s margin is an empirical residual summary. Its coverage on a new run is unknown. SIH's local combined CSV contains **16,102 rows across 775 run IDs**, matching the sum of the reported training and test counts. That match is a provenance clue. Confirm the training CSV digest and the split membership before treating any local historical rows as unseen. The local CSV has 16,100 four-AMR rows and two one-AMR rows, all at 0.46 m/s.

## Why the current model stays offline

The handoff flagged feature timing as unknown. The current [SIH dataset exporter](scripts/generate_ml_dataset.py) confirms the issue for rows generated with its implementation.

| Supplied input | What the exporter does | Proposed live replacement |
|---|---|---|
| `static_path_length_m` | Prefers the last recorded task route with at least two waypoints. This can be a route recorded after task start and can represent only one rolling-horizon segment. The fallback approximates the pickup-to-dropoff path. | Compute a deterministic static-map distance for **robot start → pickup → dropoff** from the pose known at task start. Use a shared, tested static grid path helper and classify an unreachable leg as unavailable. Record the distance per leg. |
| `corridor_occupancy_ratio` | Counts peer corridor protocol events through task end plus two seconds, then divides a scaled count by the observed task duration. That duration is also the label. | For the protected corridors intersecting the static path, divide total occupied corridor-seconds by corridor count × covered seconds in a trailing window. Reconstruct occupancy from valid ENTER and EXIT/RELEASE events received by the cutoff. An adequately observed route with no protected corridors has occupancy zero. |
| `reservation_pressure` | The handoff divides `reservation_count` by fleet size. The exporter counts all corridor protocol messages in a window from two seconds before task start through two seconds after task end, across the fleet. | Count distinct corridor access REQUESTs received in the trailing window using robot/session, corridor, and request ID, then divide by configured run fleet size. Scope the count to the route's protected corridors. Call this feature `recent_request_pressure` to distinguish it from the old definition. |
| `start_zone`, `goal_zone` | Classifies pickup and dropoff separately by map Y. South below −5 m, North above +5 m, Central otherwise. | Keep the exact same labels and boundary rules for pickup and dropoff. Reject missing or unknown zones and record the map version. The robot's pose is used separately for the first leg. |

I checked the later ARM64 log `desktop_data_collection_20261225_165128/desktop_run_001_20261225_165128/fleet_telemetry.jsonl` (run `run_1798197723`). It contains 12 completed tasks. For all 12, the exporter's corridor window selected messages after start and its last eligible planned route was also logged after start. The file can demonstrate the timing problem and serve as a replay fixture. A same-seed run is unsuitable as a final holdout until seed lineage is confirmed.

The exporter also accepts `DROPOFF_WAIT` as an ending and may associate an initial start with a later owner. A deployment dataset needs an explicit `COMPLETED` label for the same attempt. Keep the historical exporter and CSVs for reproducibility. Build a separately named point-in-time dataset and retrain when the feature meanings change. Do not pass the new snapshot values into `final_v1` and reuse its accuracy claims.

## Prediction and label contract

- **Prediction moment:** the first accepted `EN_ROUTE_PICKUP` notification for an active assignment. Produce one estimate per task attempt in the first release. Treat a new assignment epoch as a new attempt. The first release estimates time from task start through completed dropoff, including both travel legs, stalls, and dwell. It does not offer a continuously refreshed ETA.
- **Identity:** record run ID, task ID, owner robot ID, owner session ID, assignment epoch, and clock epoch. Match the same attempt's `COMPLETED` event for the label. Mark failures, reassignment, and interruptions explicitly. Keep unfinished attempts for coverage and failure analysis, separate from completed-duration error metrics.
- **Time base:** predict duration in simulation seconds using ROS message stamps and `/clock`. Retain monotonic receive time and a local receive sequence for replay ordering and latency. At T0 use data already received with source timestamps at or before T0. A delayed message may improve later snapshots and may not retroactively change a recorded prediction. Clear state on clock resets. Keep wall-time latency separate.
- **Initial window:** propose a 10-second simulation-time lookback, with snapshot freshness checks and explicit warm-up status. Tune the window only on training and validation runs. At replay boundaries and for missing events, emit missing coverage rather than fabricate an empty corridor. Start with the current warehouse map and four-AMR, 0.46 m/s profile and test additional profiles separately.
- **Fallback:** if congestion data or the model is unavailable and both static route legs are valid, use `(leg1_m + leg2_m) / configured_nominal_speed + pickup_dwell_s + dropoff_dwell_s` when the dwell durations are available. Label it a baseline estimate and omit a model interval. When the distance or task identity cannot be determined, report ETA unavailable.
- **Output:** include `predicted_duration_s`, optional `estimated_finish_sim_s`, optional interval, `prediction_status` (`model`, `baseline`, or `unavailable`), reason code, prediction time, attempt key, model version, and feature schema version. An interval needs its own versioned calibration. At display time the remaining value can count down against simulation time until completion or reassignment.

## Where to connect it

```text
Live ROS 2 subscriptions or recorded JSONL
  → task and fleet snapshot at T0
  → shared, versioned feature builder
  → baseline ETA and optional isolated LightGBM worker
  → shadow prediction records
  → dashboard once evaluation passes
```

- Listen to `/fleet/task_execution_status`, `/fleet/task_announcement`, `/fleet/robot_state`, `/fleet/corridor_protocol`, and `/clock`. Include the active assignment from each robot's namespaced `task_assignment` where needed. `TaskExecutionStatus` and `FleetHeader` already provide attempt and sequencing information. Use the map's protected corridors for the route intersection. `TrajectoryIntent` can support later features, but it is distinct from the corridor protocol messages counted by the historical exporter.
- Reuse the typed state, QoS definitions, and map/path helpers from `sih_amr_fleet`. Inspect [telemetry collection](src/sih_amr_fleet/sih_amr_fleet/data_collection_node.py) before replay. Existing JSONL execution rows omit owner session, assignment epoch, and source stamps. Corridor rows omit some freshness and ordering fields. For old replay runs use only unambiguous joins and carry provenance flags. For new runs record feature snapshots and the required message fields or a separate ETA JSONL stream with a run ID.
- Add the optional ROS adapter as a separate process using the normal Jazzy Python environment and the run's Zenoh configuration and domain. The first desktop run uses domain 11. Keep model inference in a separate CPU-only Python environment. Send small, versioned, correlated requests to a local worker using JSON lines over pipes. Bound the queue and response deadline. ROS callbacks assemble or enqueue snapshots and can always publish the baseline if the worker is slow or absent.
- Start with a separate `eta_predictions.jsonl` file alongside run telemetry. After the shadow gate, expose a versioned estimate on a read-only fleet ETA topic and extend the [dashboard bridge](scripts/dashboard_bridge_server.py) and frontend task card. Display prediction source, estimate age, and simulation seconds. Show the baseline state or unavailable reason when needed. No temporary estimate should be persisted as the measured actual travel time.
- Leave CBBA bid computation, WHCA* route costs, reservations, the corridor mutex, ORCA, the safety supervisor, and the carrier untouched. ETA-driven task or route decisions would require a separate proposal and approval under [AGENTS.md](AGENTS.md).

## Work and release gates

| Phase | Owner and deliverable | Acceptance criteria |
|---|---|---|
| 0. Establish provenance | ML teammate supplies the training and feature-generation code, data digest, train/validation/test run IDs and seeds, Python and transitive lock, observed feature ranges and categories, and representative raw inputs with expected outputs. | Confirm the historical CSV lineage and reproduce agreed golden predictions. Keep sourced metrics tagged as historical. Authenticate the artifact with its sender before loading it. |
| 1. ARM64 offline reproduction | Integration creates a dedicated CPython 3.12 environment and loads the verified handoff only in an isolated CPU worker. Replay frozen rows. Prefer a reviewed, portable export for deployment, such as a native LightGBM model plus an explicit categorical encoding contract, if golden-vector tests confirm preprocessing and prediction parity. | Native wheel installation, import and one-row/multi-row prediction smoke tests, numeric parity against reference outputs, measured latency, and tested handling of missing artifacts or invalid outputs. The zip and handoff files remain available as received. |
| 2. Fix timing and retrain | Integration implements the versioned feature and label extraction. ML teammate trains a static baseline, a simple queue-adjusted baseline, and a LightGBM candidate on the **same** point-in-time rows. Group train/validation/holdout by run and seed, keeping repeated seeds together. Deduplicate runs across desktop and laptop exports. | Snapshot replay is deterministic. Inserting post-T0 messages cannot affect the snapshot. Missing, stale, duplicated, out-of-order, and re-owned tasks have tests. Freeze the schema, artifact/checksums, split lists, and the baseline before opening the unseen holdout. |
| 3. Offline evaluation | ML and integration compare methods on untouched runs and separately on fresh ARM64 VMware runs. Report MAE, RMSE, median and P90/P95 absolute error, bias for long tasks, fallback coverage, and interval coverage and width. Break results out by layout, congestion, and run profile. | Proposed gate for team approval: at least 10% lower holdout MAE than the strongest baseline, no worse P90 absolute error, and no material regression on congested or ARM64 runs. Estimate uncertainty by grouping by run. Publish coverage and missed/failed task counts alongside completed-task metrics. |
| 4. Shadow and display | Integration adds a disabled-by-default sidecar, then a telemetry-only mode and a display mode. The operator runs the normal desktop workflow. Frontend adds ETA presentation after the shadow comparison passes. | On the VM, aim for warm end-to-end worker p95 under 50 ms and a proposed 100 ms response deadline. Measure these under the GUI workload. Verify a failed, slow, stale, or disabled model leaves the fleet and dashboard usable. Compare matching-seed runs with ETA off/on for task progress, coordinator responsiveness, safety events, and simulator overhead. The release can roll back by disabling the sidecar and hiding the field. |

LightGBM 4.7.0 publishes a Linux ARM64 wheel. PyPI also lists CPython 3.12 ARM64 wheels for the pinned NumPy, pandas and scikit-learn releases, plus a platform-independent joblib wheel. The VM currently has system NumPy 1.26.4, so keep the model pins and their transitive dependencies out of the ROS interpreter. The full dependency resolution and artifact loading remain to be tested. [LightGBM](https://pypi.org/project/lightgbm/4.7.0/#files) · [NumPy](https://pypi.org/project/numpy/2.4.4/#files) · [pandas](https://pypi.org/project/pandas/3.0.2/#files) · [scikit-learn](https://pypi.org/project/scikit-learn/1.8.0/#files) · [joblib](https://pypi.org/project/joblib/1.5.3/#files)

Treat the joblib artifact as executable input at load time. Confirm its source and checksum, then load with the original dependency versions in an isolated environment without credentials or unnecessary network access. The version and architecture checks alone do not establish prediction parity. [scikit-learn model persistence](https://scikit-learn.org/stable/model_persistence.html)

## First implementation slice after approval

1. Obtain the training recipe, split manifest, and golden vectors from the ML teammate. Keep the delivered artifact as an offline reference.
2. Write a static-route baseline and a replay harness over the existing logs. Add a point-in-time snapshot fixture from the 12-task ARM64 run and tests for late events, label matching, and fallback.
3. Produce a versioned dataset from replayable run archives and report what fraction can be reconstructed with adequate timestamps and identity. Record new runs only where the older logs lack the necessary evidence.
4. Retrain, compare with the frozen baselines, and move to the shadow adapter only after the point-in-time evaluation passes.

This review inspected the extracted files, project sources, CSVs and recorded telemetry. No pickle was deserialized, no ML packages were installed, and no simulation was started.

## Pre-bid ETA shadow mode

The desktop runner enables shadow collection by default. The launch command above also runs the shadow observer. Set `SIH_ETA_BID_SHADOW=false` to disable pre-bid collection while keeping task-start ETA monitoring.

The recorder takes one shared snapshot per task announcement and submits a model input for each expected robot with a fresh, valid pose. In the shadow adapter, the candidate's straight-line approach to pickup is added to the pickup-to-dropoff distance proxy. Both congestion fields use only messages already received in the trailing 10 simulation seconds. The log marks a quiet window as `no_events_observed`. The features are tagged `final_v1_bid_live_proxy_1` and `training_feature_parity=false`.

| Record in `fleet_telemetry.jsonl` | Evidence |
|---|---|
| `eta_shadow_prediction` | Candidate, source task identity, cutoff, five input values, pose timing, corridor evidence, and the model's ETA and empirical bounds or an unavailable reason. |
| `eta_shadow_first_bid` | First BID observed for a task, robot, bidder session, and auction epoch, including the bidder's ROS source stamp and the observer's receive time. |
| `eta_shadow_bid_comparison` | Whether the forecast was ready before the BID in simulation time, arrived after it, fell on an unresolved same tick, or was unavailable. The observer records `received_at_bidder_verified=false`. |
| `eta_shadow_summary` | Run totals for candidates, usable forecasts, first observed bids, and timing classes. |

The desktop summary shows the number of predictions ready before the first observed BID in simulation time. A timestamp comparison at the recorder does not prove that the bidding node received a forecast. This mode never sends ETA to the bidders.

## Proposed CBBA scoring experiment

### Pre-bid availability audit

The intended order is candidate snapshot → handoff inference → candidate cost → CBBA BID. Key each forecast by task-source session and sequence, task ID, candidate robot, and auction identity. Build one immutable input row for each expected robot from a shared snapshot cutoff. Record source and receive timestamps for the inputs, inference completion time, candidate receive time, and the actual first-BID freeze time. Use the supplied `inference.py` with its verified `final_eta_pipeline.pkl` and record the point estimate and empirical interval. CBBA continues to select the winner using its bid and claim protocol.

In ARM64 run `run_1798197723`, the central recorder saw 64 first BID events across 16 tasks. Before its corresponding BID observation it had task geometry for 64/64, a valid candidate pose within one simulation second for 61/64, and at least one corridor message in the preceding 10 simulation seconds for 12/64. Existing logs use the recorder's receive timestamps rather than each bidder's receive time. A quiet 10-second interval can reflect an idle corridor or incomplete history. Those records do not establish locally synchronized corridor state. On the first task, two robots logged their first BID 3.8 ms and 7.9 ms after receiving the task. A worker that starts inference at announcement can therefore miss the first bid.

For training rows produced by the inspected exporter, the exact `corridor_occupancy_ratio` and `reservation_pressure` are unavailable at T0. They depend on an interval ending after task execution; occupancy uses the completion duration itself. Verify whether the teammate actually trained on that exporter revision. The live histories can produce explicitly versioned proxies, such as trailing occupancy reconstructed from protected-corridor state and request pressure over the same window. Sparse or stale history must be distinguishable from a measured zero. Start and goal zones can use the existing pickup and dropoff classification. Validate the static distance definition against training as well: the exporter may use a later route and the fallback uses pickup-to-dropoff geometry, which is the same for all candidates of a task. A candidate-specific robot-to-pickup route component changes that feature definition and needs a separate proxy version or retraining.

### Shadow before scoring

1. Collect pre-bid snapshots and forecasts for every candidate. Compare candidate input rows as well as scores. If all candidates have the same usable inputs, identical ETAs are expected and the experiment has little allocation value. Do not fabricate a difference from robot ID.
2. Check coverage per candidate and per task, feature freshness and range, dropped or late forecasts, and whether the candidate received its prediction before the first BID froze. Backfill actual duration only for the winner's matching completed attempt. There is no observed counterfactual duration for the losing candidates.
3. Start by logging this in the normal desktop run as a shadow exercise. An ETA that arrives late can be reported for coverage and must not be applied to a frozen bid. Exact feature parity or explicit approval of versioned proxies is a prerequisite to letting ETA influence bids.
4. If an ETA must influence every candidate's first bid, schedule the snapshot and inference before the task is made available for bidding. This requires a bounded task-admission step with a separate timing and failure review. The default-off experiment below leaves normal auction timing in place and uses the baseline when an ETA misses the deadline.

### Default-off scoring experiment

After approval and the feature and timing checks, the proposed `SIH_ETA_CBBA_ENABLED=true` mode would add a capped travel-cost adjustment immediately before the existing priority discount and busy adjustment:

```text
baseline_travel_s = existing CBBA map distance / nominal speed
delay_s = max(0, model_eta_s - model_features_static_distance_s)
adjustment_s = min(0.10 × delay_s, 0.10 × baseline_travel_s, 30 s)
bid_travel_s = baseline_travel_s + adjustment_s
```

Use an estimate only when its candidate, task identity, schema, timestamp, and value are valid before the first bid freezes. Otherwise the adjustment is zero. Preserve BID/CLAIM, quorum, tie-breaking, busy penalties, routing, and safety. Log the original bid cost, estimate, bounds, adjustment, resulting cost, and reason in the desktop telemetry.

Unit tests would cover after-T0 events, quiet versus missing corridor data, cap arithmetic, identity and expiry, late arrival, disabled mode, and fallback. An operator-run paired comparison on matching seeds would report coverage, winner changes, makespan, task outcomes, and safety events. One flag switch returns the original scoring path.
