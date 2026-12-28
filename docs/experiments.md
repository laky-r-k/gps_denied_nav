# Experiments

No experiment logs, datasets, plots, or numerical measurements are checked into this repository. The node implementations provide capabilities and output topics; they do not establish that an experiment succeeded.

## Available measurement

The `evaluation` node compares `/nav/odometry` with simulator `/survey/truth`. It linearly interpolates truth between two bracketing samples (skipping truth intervals over 0.1 s) and publishes the running horizontal RMSE to `/evaluation/horizontal_rmse_m`:

\[
\mathrm{RMSE}_{xy}=\sqrt{\frac{1}{N}\sum_{i=1}^{N}\left[(\hat{x}_i-x_i)^2+(\hat{y}_i-y_i)^2\right]}.
\]

Units are metres if the coordinate frames and origins agree. The node does not save raw samples, final error, maximum error, drift rate, computational timing, or plots. Record those separately for an experiment report.

## Experiment status

The following are reasonable test plans based on the implemented components. Results are intentionally marked unavailable until measured.

### 1. Stationary IMU initialization and drift

- **Objective:** Observe initialization behavior and position drift while the aircraft remains stationary.
- **Hypothesis:** Small residual acceleration/attitude errors cause integrated position to change over time.
- **Experimental setup:** Start Gazebo and PX4 with aircraft stationary; run local navigation and capture `/nav/odometry`, `/nav/imu`, and `/nav/pressure` with timestamps.
- **Sensor inputs:** Simulated IMU orientation, angular velocity and specific force; pressure.
- **Procedure:** Keep the aircraft stationary through the 500-sample initialization, then record a fixed-duration interval without moving the aircraft.
- **Evaluation metrics:** Initialization time, horizontal and vertical drift rate, final displacement, attitude, sensor rates.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** Validate the truth frame and the spawn-seeded initial position before interpreting drift.

### 2. IMU-only dead reckoning baseline

- **Objective:** Characterize the optional `gpsdeniednav` baseline.
- **Hypothesis:** Position error grows with time under inertial integration.
- **Experimental setup:** Run the `baseline:=true` executable in an isolated session, accounting for the fact it shares `/nav/odometry` with fusion if both run together.
- **Sensor inputs:** IMU only.
- **Procedure:** Capture baseline estimate and Gazebo truth during a repeatable trajectory.
- **Evaluation metrics:** Horizontal RMSE, final/max position error, drift rate, runtime and message rate.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** Baseline node's calibration and frame assumptions differ from `sensor_fusion`; don't combine both publishers on one output topic when computing a score.

### 3. Optical-flow tracking

- **Objective:** Measure feature tracking continuity and motion estimates over the simulated terrain.
- **Hypothesis:** Textured scenes support more stable tracking than low-texture scenes.
- **Experimental setup:** Run `visual_odometry`; record `/vo/tracking`, `/vo/flow_px`, and `/vo/tracks`.
- **Sensor inputs:** 640 × 480 downward camera stream.
- **Procedure:** Fly or replay runs at documented heights, speeds, turns, and terrain regions; keep all other settings fixed between conditions.
- **Evaluation metrics:** Accepted-pair fraction, inlier count/fraction, interruption count and duration, processing rate, pixel-flow error against a selected reference.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** The feature node rejects poor texture, weak spatial coverage, large scale change, and long timestamp gaps. Its flow is image displacement, not a global position.

### 4. Visual-inertial/pressure estimation

- **Objective:** Assess fusion of inertial propagation with pressure height and visual-flow velocity observations.
- **Hypothesis:** Accepted visual observations can constrain horizontal drift under conditions where optical tracking remains reliable.
- **Experimental setup:** Run local mode with bridge enabled; capture all sensor and output topics plus truth.
- **Sensor inputs:** IMU, pressure and camera-derived `/vo/flow_px`.
- **Procedure:** Repeat a mission/trajectory with fixed starting conditions and record timestamps, parameters, and software revisions.
- **Evaluation metrics:** Horizontal/vertical RMSE, final/max error, drift, observation acceptance/rejection counts, sensor gaps and compute time.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** Current fusion uses Gazebo attitude, a fixed initialization procedure, independent axis filters and fixed variances. These assumptions require calibration/validation.

### 5. Terrain survey and assisted navigation

- **Objective:** Test whether survey images produce repeatable, correctly located terrain matches.
- **Hypothesis:** A map surveyed over textured terrain yields accepted map matches on revisits with compatible viewpoint.
- **Experimental setup:** Run a fresh `survey` map directory, then run `test` against that directory; retain survey data and truth.
- **Sensor inputs:** Camera imagery and Gazebo truth for survey; camera imagery for map test.
- **Procedure:** Repeat passes over surveyed areas and include challenging texture/altitude/viewpoint cases; preserve both successful and rejected match logs.
- **Evaluation metrics:** Match/inlier rate, position error, ambiguity rejection rate, interruptions, latency and compute time.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** Current method uses ORB/homography with geometric gates and a flat-ground projection. Map compatibility, illumination, altitude and attitude effects need measurement.

### 6. Estimated trajectory against ground truth

- **Objective:** Evaluate the fused output over a complete mission.
- **Hypothesis:** To be specified before collecting data; do not set after inspecting results.
- **Experimental setup:** Run `evaluation:=true`; record `/nav/odometry`, `/survey/truth`, and `/evaluation/horizontal_rmse_m` with bag metadata.
- **Sensor inputs:** Fusion inputs plus Gazebo dynamic pose for evaluation only.
- **Procedure:** Verify frame origin/alignment, timestamp continuity, and mission start/end before calculating metrics.
- **Evaluation metrics:** Horizontal RMSE, final/max error, drift by mission segment, availability and runtime.
- **Results:** Not recorded.
- **Observations:** Not recorded.
- **Limitations:** Truth is only an evaluator/survey input; it is not fused into `sensor_fusion`. Coordinate compatibility must be independently confirmed.

## Reproducible experiment record

Copy this template for each run:

```markdown
### Run ID and date
- Objective / pre-registered hypothesis:
- Repository commit and uncommitted changes:
- Host OS, ROS 2 / Gazebo / PX4 versions:
- World, model, mission, PX4 parameters, ROS launch arguments:
- GZ_PARTITION and relevant environment variables:
- Initial pose and coordinate frame/origin:
- Sensors/topics and measured rates:
- Procedure, duration, and exclusion rules:
- Raw data location and checksum:
- Metrics (units, sample count, time interval):
- Results (including failures and missing data):
- Observations and limitations:
- Plots/artifacts:
```

Do not publish RMSE without the run duration, valid sample count, coordinate-frame definition, and a description of how truth and estimate timestamps were aligned.
