# Roadmap

Planned improvements and exploration areas for the trajectory reconstruction engine, tooling, and visualization workbench.

## 1. Reproducible scenarios

Create a seeded generator for crossing trajectories, turns, gaps, clutter and varying observation rates. Save both observations and known synthetic identities. Check deterministic replay and validate input constraints.

## 2. Measurement and evaluation

Define transparent matching rules and report identity switches, fragmentation, false tracks, missed observations and position error. Verify the evaluator against small hand-calculated examples. Keep seeds for tuning separate from held-out evaluation seeds.

Support optional reference inputs alongside `plots.json`: one tracked-target file per radar and a ground-truth file with target IDs and timestamps. Define and document schemas, units, coordinate frames and time zones. Align asynchronous observations with a stated maximum time gap and explicit interpolation policy; match identities consistently and report unmatched samples. Compare reconstructed tracks, individual radar tracks and fused tracks against the same matched ground truth. Report MSE (m²), RMSE and other position errors (m), association metrics and sample counts; define detection/identity accuracy precisely and never treat unavailable ground truth as zero error. Check metrics on hand-calculated fixtures, missing data and time offsets.

Use the included converted Radar A and Radar B scenario and extracted GPS reference columns as optional local validation inputs. These are synthetic data; the converted radar files are not ground truth and may contain radar track reports rather than raw detections. Preserve that distinction through conversion.

## 3. Interactive local workbench

Build a local browser interface for selecting scenarios, inspecting detections and tracks, and stepping through time. Show parameters, uncertainty and the meaning of the metrics. Verify the workflow with browser automation and without an external map or account.

During playback, provide an inspectable HUD inspired by the original Python visualization: timestamp, target ID, position, speed, heading, lifecycle state (including coasting), certainty, confidence and, when reference data is available, current and accumulated errors such as MSE and RMSE. Distinguish bearing/heading from a sensor reading and document any association cost; display units, sample counts and unavailable values. Keep certainty and confidence labeled as heuristic scores, not probabilities. Allow layers for raw input, individual radar tracks, ground truth and fused tracks, with a legend and visible source attribution.

Show the predicted trajectory for each displayed eligible target as a distinct, selectable layer during playback. Expose `prediction_horizon_s` (forecast horizon in seconds; zero disables forecasting) and `prediction_step_s` (sampling interval) in the interface and configuration. Recompute predictions from the state at the current playback time rather than displaying only the final snapshot. Clearly distinguish predicted and observed positions, show the time horizon and uncertainty when available, and handle unconfirmed, coasting and expired tracks consistently with the tracker. Verify configurable horizons, step sizes, zero horizon, multiple targets and playback changes against deterministic fixtures.

Draw radar and target symbols using bundled or locally generated SVG assets so icons do not depend on an internet connection. Optionally accept a radar position and display its symbol and a configurable beam sector pointing from that position toward the currently selected detection. Treat this as a visualization of bearing, not proof of the radar's true antenna orientation or beam width; if multiple detections occur at once, expose the selected detection and its sensor, and hide the beam when position or selection is unavailable.

Explore NASA WorldWind as a visualization option, subject to platform and dependency compatibility. For offline desktop environments without internet access or dedicated GPUs, investigate a browser-based globe such as CesiumJS with locally bundled assets and a 2D fallback. Demonstrate offline operation before choosing the renderer; do not rely on online imagery or accounts.

## 4. Replay and radar simulator

Separate file parsing, a simulation clock, event scheduling, tracking and output transport. Replay a file using recorded timestamp intervals, a configurable fixed interval, an acceleration factor, or an unthrottled mode. Define equal timestamps, ordering, pause/resume, restart and end-of-file behavior; check emitted order and timing using an injectable clock rather than fragile wall-clock tests.

Add a local radar simulator that listens on a configurable port and sends replayed detections to connected clients. Specify framing and units, connection/disconnection behavior, backpressure and multiple-client behavior. Use loopback and synthetic observations for development; verify clients receive the same ordered events under each replay mode. Keep network I/O separate from the replay engine.


### Replay verification

Implement `ReplayVerificationTest` so that `bash verify-replay.sh` verifies the completed replay and simulator. Use `examples/plots.json` to check that every plot is emitted in the correct order with its original fields. Use a controllable clock to verify recorded timing, speed multipliers, fixed intervals, unthrottled playback, pause, resume, restart and end-of-file behavior. Start the simulator on a loopback port and verify that a client receives the same ordered detections. Keep the existing reconstruction tests passing. The script must report the failed check and return a nonzero exit code on failure, and print `REPLAY VERIFICATION PASSED` only after all checks pass.

## 5. Multi-radar fusion

Ingest observations or tracked targets from multiple identified radars with independent timestamps, positions, uncertainties and coordinate frames. Align observations in time and space, associate likely corresponding targets, maintain a fused identity and retain links to the contributing radar tracks. Handle gaps, contradictory measurements, crossings and uncertain matches without silently merging unrelated targets. Display each sensor's tracks and fused tracks in distinct selectable layers, with clear association links and contributing sources. Test deterministic synthetic cases, including asynchronous arrivals and crossings, and compare fused and single-radar errors against the same ground truth. Account for correlated track errors before claiming a fusion improvement.

## 6. Explainable target categories

Explore configurable, rule-based classification from estimated speed and altitude, reporting the values, thresholds and uncertainty behind each result. Include an unknown/ambiguous category and avoid claiming reliable identification from these two features alone. Test overlapping ranges, boundary values, missing altitude and noisy or insufficient observations. This is a heuristic, not a learned model.

## 7. Motion and association experiments

Compare the existing constant-velocity model with a maneuver-aware alternative and compare association policies on the same held-out scenarios. Explain failure modes and computational cost; do not assume a more complex method is better.

### Kinematic filter pipelines and selection

The Java estimator supports the following 11 selectable horizontal-velocity pipelines. The output-coordinate rule is separate from the selected velocity estimator.

1. `raw` — unfiltered finite differences.
2. `moving_average` — moving average.
3. `alpha_beta` — alpha-beta filter.
4. `savgol` — Savitzky–Golay smoothing.
5. `kalman_rts` — Kalman filter and RTS smoother.
6. `huber_kalman_rts` — robust Huber Kalman and RTS smoother.
7. `median_only` — median/Hampel outlier filtering.
8. `hampel_moving_avg` — Hampel followed by moving average.
9. `hampel_savgol` — Hampel followed by Savitzky–Golay.
10. `hampel_kalman_rts` — Hampel followed by Kalman RTS.
11. `hampel_directional` — Hampel followed by direction-compatible smoothing.

Expose pipeline selection in the workbench. The CLI and `kinematic_filter_method` already select a pipeline and reject unknown names. Expand validation of speed, heading and positions against deterministic fixtures for every pipeline, including short tracks, outliers, missing or duplicate timestamps and heading wraparound. Test selection end to end and document algorithm and parameter choices.

### Forecast propagation using the Kalman library

Review the implementation behind `prediction_horizon_s`, which currently performs **manual state and covariance propagation** using transition and process-noise matrices. Investigate constructing an independent filter from a deep copy of the current posterior state and covariance, then using Hipparchus's native prediction facilities to propagate each future step. Verify the library API and its support for prediction without a measurement: a Kalman **update/correction** must only run when an actual measurement exists, not with fabricated future observations. If no prediction-only API or safe clone is available, document the limitation and use the library-supported equivalent without mutating the live track.

Preserve horizon and step semantics, timestamps, process noise, covariance and handling of coasting. Compare results against deterministic analytical cases and the existing implementation, including non-integer steps and zero horizon; verify repeated forecasts do not change the live state, covariance, history or lifecycle clocks.

## 8. Scale and resilience

Measure runtime and memory over increasing numbers of detections and targets, then improve bottlenecks supported by measurements. Check malformed input, duplicates, irregular timestamps and reproducibility. Establish numeric targets after measuring a baseline.

## 9. Deliverable

Make scenarios, reports and visualizations accessible on the offline desktop. A meaningful end state would let a user generate a scenario, reconstruct it, inspect a crossing and reproduce a report with known synthetic ground truth. Define measurable thresholds after baseline measurements rather than presenting unverified goals as results.
