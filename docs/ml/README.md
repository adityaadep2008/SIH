# ETA training handoff

For live deployment and analysis, see the [ETA integration plan](../../ML_ETA_INTEGRATION_PLAN.md) and [December scoring pilot](../../CURRENT_IMPLEMENTATION_GUIDE.md#12-arm64-ml-scoring-pilot). The notebook and CSV provenance below describes the original `final_v1` artifact. The bid-time runtime uses versioned feature proxies and logs `training_feature_parity=false`.

The [executed notebook](multi-amr-travel-time-prediction.ipynb) and its [PDF export](multi-amr-travel-time-prediction.pdf) were supplied by the ML teammate and preserved as reference material. Neither is needed to launch the desktop simulation.

The notebook reads `collected_datasets_combined-1.csv`. The CSV from the supplied ZIP is byte-for-byte identical to the existing local `collected_datasets_combined.csv`. Its SHA-256 is `67a6010f37dcf0af23265877ed6eb9de70a9c7462b47a6702ac6fd092180fd8d`. The handoff copy is stored in `~/amr_ws/migration/ml-training-handoff/`.

The notebook uses `GroupShuffleSplit` by `run_id`, held at 20% with random state 42, followed by grouped folds. It derives reservation pressure from the CSV's `reservation_count / fleet_size` and takes occupancy and travel duration from existing CSV fields. The fitted `final_v1` model and its five-feature schema are the same runtime handoff already used by SIH. Feature timing and model training are deferred until after the live logging test.
