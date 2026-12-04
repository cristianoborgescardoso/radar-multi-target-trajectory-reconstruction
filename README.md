# Multi-Target Trajectory Reconstruction

Multi-Target Trajectory Reconstruction is a Java project for reconstructing and analyzing the trajectories of multiple moving objects from timestamped 3D detections. Its current tracking engine uses coordinate transformations, Kalman filtering, data association and track lifecycle management. It exports reconstructed tracks and short-term forecasts. Planned features include configurable replay, a radar simulator, rule-based target categorization and an interactive visualization interface.

## Run

The `--kinematic-filter-method` option selects the horizontal velocity estimator:
`raw`, `moving_average`, `alpha_beta`, `savgol`, `kalman_rts`,
`huber_kalman_rts`, `median_only`, `hampel_moving_avg`, `hampel_savgol`,
`hampel_kalman_rts` or `hampel_directional` (default). For example, append
`--kinematic-filter-method raw` to the command below. Unknown names are rejected
before processing input.

The Kalman pipelines use the project's Hipparchus process and noise parameters.
The estimator treats repeated timestamps as a minimum 1 µs interval for finite
differences. The selected pipeline determines horizontal velocity; output
coordinates use the existing RTS coordinate-output rule.

Requires Java 21 and Maven. Dependencies must be available locally or through a Maven mirror.

```sh
mvn test
mvn package
mkdir -p output
java -jar target/multi-target-trajectory-reconstruction-1.0.0.jar examples/synthetic-plots.json output/tracks.json
```

To generate an offline diagnostic PNG, supply a third positional argument:

```sh
java -jar target/multi-target-trajectory-reconstruction-1.0.0.jar examples/synthetic-plots.json output/tracks.json output/plots.png
```

The image shows East versus North in the tracker's mean-origin ENU frame, colored by elapsed time, and altitude versus elapsed time, colored by East position. Marker shapes distinguish confirmed, rejected, and unconfirmed or unassigned plots; rejection does not prove clutter. Overlapping markers can obscure individual points. Timestamps are required by the input format; duplicate timestamps are supported.

Both `examples/synthetic-plots.json` and `examples/plots.json` are synthetic datasets containing no real observations. The CLI exports JSON and CSV artifacts; run with `--help` to see all available options and configuration overrides.

## Example and validation files

- `examples/synthetic-plots.json`: five invented, timestamped positions for a quick CLI smoke test.
- `examples/plots.json`: a larger example containing 783 position records for trajectory reconstruction.
- `datasets/radar-scenario-2-2/radar-a-converted.json` and `radar-b-converted.json`: synthetic radar track reports converted into the input plot schema. They are not guaranteed to be pre-tracking sensor detections; Radar B's conversion also applies a classification filter. Each file can be run separately as CLI input.
- `datasets/radar-scenario-2-2/reference-1.csv` and `reference-2.csv`: GPS reference logs reduced to UTC timestamp, latitude, longitude and the original altitude column, one file per target. Altitude has not been transformed to a common vertical datum. These CSV files are not yet accepted by the Java CLI and are not automatically matched with the radar records.

The scenario files are synthetic validation data. Reference alignment, matching and error metrics are planned; the existing CLI reconstructs tracks but does not calculate MSE against these CSV files.

## Provenance and limitations

The current implementation runs offline, and is experimental, not an operational surveillance system. It uses hand-selected assumptions and has not been independently validated against held-out reference data. Its confidence values are heuristics, not calibrated probabilities. Results on synthetic data do not establish real-world performance.

See [ROADMAP.md](ROADMAP.md) for possible directions.
