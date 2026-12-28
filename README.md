# Fixed-Wing UAV Simulation: Waypoint Navigation and Optical Flow

A fixed-wing UAV simulation workspace focused on PX4 waypoint navigation and camera-based optical-flow visualization. It runs a custom camera-equipped Cessna in Gazebo Harmonic and uses QGroundControl to load a waypoint plan. Optical flow is shown as image motion; it is not presented as a validated GPS-denied navigation solution.

**Stack:** C++17 · ROS 2 Humble · Gazebo Harmonic · PX4 SITL · OpenCV · Eigen · QGroundControl

## Demonstration

Captured demonstrations are stored in `assets/demos/`. See [assets/README.md](assets/README.md) for the media inventory.

### Takeoff

![Cessna takeoff in Gazebo](assets/demos/takeoff.gif)

### Landing

![Cessna landing in Gazebo](assets/demos/landing.gif)

### Waypoint navigation

![QGroundControl waypoint navigation in Gazebo](assets/demos/waypoint_navigation.gif)

### Optical flow

![Optical-flow feature tracking](assets/demos/optical_flow.gif)

## Project Overview

GPS-denied navigation must estimate motion from onboard sensors when satellite position is unavailable. Integrating inertial measurements can accumulate drift, while camera observations can show relative image motion. The current showcase is limited to the PX4/QGroundControl waypoint workflow and camera optical-flow visualization.

PX4 handles simulated aircraft control and waypoint execution. ROS 2 optical-flow processing is a separate visualization path. Other estimator and map-matching code exists, but it has not been validated and is treated as future work here. No experimental navigation estimate is fed back into PX4.

## Key Features

### Current project focus

- Fixed-wing Cessna simulation using Gazebo and PX4 SITL.
- QGroundControl waypoint mission workflow. Load and start the plan through QGroundControl.
- Downward-camera feature tracking and optical-flow visualization in ROS 2.

The four recordings above will show takeoff, landing, waypoint navigation, and optical flow after they are captured. A waypoint demonstration shows the simulation workflow; it does not validate the experimental navigation estimator.

### Experimental code awaiting validation

IMU dead reckoning, sensor fusion, metric visual odometry, terrain matching, and evaluation nodes are present in source. No measured results are included, so these are not current demonstrated features. See [Future Work](#future-work).

## System Architecture

```mermaid
flowchart LR
  QGC[QGroundControl\nwaypoint plan] <-->|MAVLink| PX4[PX4 SITL]
  PX4 <-->|PX4 Gazebo integration| GZ[Gazebo Harmonic\nBaylands + Cessna]
  GZ -->|camera image| Bridge[ros_gz_bridge]
  Bridge -->|ROS 2 Image| VO[visual_odometry\nfeature tracking]
  VO -->|/vo/tracks and /vo/flow_px| View[optical-flow visualization]
```

The PX4 flight-control path and ROS optical-flow path are separate. Other estimator/map nodes are documented as experimental source code; they are not shown as part of the current showcase. See [architecture.md](docs/architecture.md) for the full repository implementation.

## Technology Stack

| Technology | Role in this repository |
|---|---|
| C++17 | ROS 2 nodes and estimator/map logic |
| Python 3 | QGC-plan to Gazebo spawn-pose helper and ROS launch description |
| ROS 2 Humble | Experimental node graph and messages (the sources identify Humble; OS version is not pinned) |
| Gazebo Harmonic / Gazebo Sim 8 | World, aircraft, sensors, simulation and truth transport |
| PX4 SITL | Flight-control stack using the configured Cessna airframe |
| QGroundControl | Manual plan loading and flight-control UI; not launched/configured by repository scripts |
| OpenCV | Optical flow, ORB features, homography and image handling |
| Eigen | Quaternion, vector and Kalman-state math |
| MAVLink | QGroundControl-to-PX4 control/telemetry link (provided by PX4; no project-specific MAVLink node) |
| CMake, ament_cmake, Colcon | ROS 2 package build |
| Bash | Simulation startup scripts |

## Simulation Environment

`worlds/baylands.sdf` defines an ODE world with a 4 ms maximum step and 250 Hz update rate, WGS84 ENU coordinates near Baylands, plus remote Baylands park and coast-water assets. `models/rc_cessna_camera/model.sdf` has an IMU (250 Hz), navsat (30 Hz), barometer (50 Hz), magnetometer (100 Hz), airspeed sensor (30 Hz), and a downward camera at a 0.05 m body-frame offset. The camera is configured for 640 × 480 RGB at 20 Hz, 90° horizontal FOV, and a 0.1–2000 m clip range. The ROS visual-odometry node converts incoming images to monochrome.

`start_gazebo.sh` sources the PX4 build's Gazebo environment, sets a dedicated `GZ_PARTITION`, starts the Baylands server, spawns `rc_cessna_camera_0` using the current `missions/baylands_01/bayland.plan`, and starts the GUI. The model and world remain in this repository; PX4 is expected in a separate checkout. Details: [simulation.md](docs/simulation.md).

## ROS 2 Optical-Flow Demo

| Node | Inputs | Outputs | Purpose |
|---|---|---|---|
| `visual_odometry` | `/cessna/camera/image_raw` (`sensor_msgs/msg/Image`) | `/vo/tracks` (`Image`), `/vo/flow_px` (`geometry_msgs/msg/Vector3Stamped`), `/vo/tracking` (`std_msgs/msg/Bool`) | Feature tracking and image-plane displacement for the optical-flow display |
| `cam_reader` | `/cessna/camera/image_raw` (`sensor_msgs/msg/Image`) | — | Optional image dimension diagnostic; not started by the navigation launch |

The camera image is bridged from Gazebo to ROS 2. The optical-flow output is pixel displacement and feature visualization, not a validated metric position estimate. The launch file also starts unvalidated experimental nodes by default; see [ros2.md](docs/ros2.md) for its actual behavior before running it.

## Optical-Flow Method

- The node detects Shi–Tomasi corners, tracks them with pyramidal Lucas–Kanade in forward and backward directions, then fits a partial-affine model with RANSAC and inlier/coverage checks.
- `/vo/flow_px` is a two-dimensional pixel displacement between camera frames. It is not an absolute position estimate.
- Tracking can reset when features, fit quality, image size, or frame timing fail the configured checks.

Source-level algorithm details and other unvalidated experimental code are documented in [algorithms.md](docs/algorithms.md).

## Experimental ROS Modes (Not Yet Validated)

The launch file also exposes `local`, `survey`, and `test` modes for research nodes. They are not part of the current showcase and need end-to-end validation. See [ros2.md](docs/ros2.md) for implementation details.

## Experimental Results

No recorded experimental datasets, plots, or numerical results are currently present in the repository. The evaluator publishes a running horizontal RMSE when truth and estimate timestamps overlap; this is an implementation feature, not evidence of accuracy.

For paired estimate and reference samples, horizontal RMSE is

\[
\mathrm{RMSE}_{xy}=\sqrt{\frac{1}{N}\sum_{i=1}^{N}\left[(\hat{x}_i-x_i)^2+(\hat{y}_i-y_i)^2\right]}.
\]

Do not interpret this as a validated result until it is recorded with a reproducible setup. Experiment templates and required metrics are in [experiments.md](docs/experiments.md).

## Repository Structure

```text
.
├── assets/                 # Documentation media inventory and future captures
├── docs/                   # Detailed project documentation
├── missions/baylands_01/   # QGroundControl plan and runtime spawn profile
├── models/rc_cessna_camera # Aircraft SDF, configuration and meshes
├── ros2_ws/src/gps_denied_nav
│   ├── launch/             # Navigation modes and node orchestration
│   ├── src/                # ROS 2 nodes and navigation/map math
│   └── tests/              # Math and map-matching test programs
├── scripts/                # Gazebo, PX4 and plan-pose startup helpers
└── worlds/                 # Baylands and default SDF worlds
```

## Installation

The ROS package sources target ROS 2 Humble and require Gazebo Sim / Gazebo Transport development dependencies, OpenCV, Eigen, `ros_gz_bridge`, and a PX4 SITL build. This repository does not pin an Ubuntu release, PX4 revision, QGroundControl version, or dependency lockfile. Follow [installation.md](docs/installation.md) and set `PX4_DIR` to your PX4 checkout if it is not at the script's default location.

## Running the Simulation

Build the ROS 2 workspace once (from this repository root):

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select gps_denied_nav
```

Then use separate terminals. Start Gazebo (server and GUI) first:

```bash
cd /path/to/gps-denied_sim
./scripts/start_gazebo.sh
```

Start PX4 SITL in another terminal:

```bash
cd /path/to/gps-denied_sim
./scripts/start_px4.sh
```

Start QGroundControl separately, connect over its PX4 MAVLink link, load `missions/baylands_01/bayland.plan`, then arm/start the mission using the QGroundControl UI. There is no repository QGroundControl launcher or automatic mission uploader.

The current Gazebo script does not create the spawn JSON required by ROS launch. After the model is spawned, create it manually in another terminal:

```bash
cd /path/to/gps-denied_sim
python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0
```

Then start ROS navigation:

```bash
cd /path/to/gps-denied_sim
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch gps_denied_nav navigation.launch.py mode:=local
```

Display the camera or tracking overlay in additional terminals:

```bash
ros2 run rqt_image_view rqt_image_view /cessna/camera/image_raw
ros2 run rqt_image_view rqt_image_view /vo/tracks
```

Inspect estimates, tracking and evaluation:

```bash
ros2 topic echo /nav/odometry
ros2 topic echo /vo/tracking
ros2 topic echo /evaluation/horizontal_rmse_m
```

See [simulation.md](docs/simulation.md) for startup sequence, partition expectations, and mission workflow.

## Current Limitations

- Inertial integration is sensitive to attitude, bias, timing and initialization errors and will drift.
- The visual metric diagnostic assumes a fixed height and a downward camera; monocular image scale is not independently observable here.
- Visual tracking depends on texture and can reset on weak features, poor spatial coverage, scale changes, or timing gaps.
- Terrain matching assumes compatible 640 × 480 imagery, near-level views, sufficient texture, a surveyed map, and the implemented flat-ground projection.
- Fusion uses Gazebo IMU orientation, separate axis filters without cross-axis covariance, fixed observation variances, and strict time/height gates.
- Coordinate alignment between Gazebo, survey truth, camera and estimator must be maintained.
- No validated closed-loop GPS-denied flight or PX4 external-vision feedback is implemented.

## Future Work

- [ ] Validate camera calibration and convert optical flow into a reliable metric motion estimate.
- [ ] Validate IMU dead reckoning and sensor fusion with repeatable experiments.
- [ ] Validate terrain-map survey and matching across altitude, attitude, lighting and texture changes.
- [ ] Validate the ROS `local`, `survey`, and `test` launch modes and their generated spawn-profile workflow.
- [ ] Verify coordinate frames, sensor synchronization and evaluation against simulator truth.
- [ ] Automate experiment recording, metrics and plot generation.
- [ ] Implement and validate external-vision integration with PX4.
- [ ] Evaluate closed-loop GPS-denied navigation and hardware-in-the-loop behavior.

## References

- [PX4 User Guide: Gazebo Simulation](https://docs.px4.io/main/en/sim_gazebo_gz/)
- [Gazebo Sim documentation](https://gazebosim.org/docs/harmonic/)
- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [ros_gz documentation](https://github.com/gazebosim/ros_gz)
- [OpenCV documentation: Optical Flow](https://docs.opencv.org/4.13.0/d4/dee/tutorial_optical_flow.html)
- Shi and Tomasi, “Good Features to Track,” 1994, [DOI: 10.1109/CVPR.1994.323794](https://doi.org/10.1109/CVPR.1994.323794)
- Lucas and Kanade, “An Iterative Image Registration Technique with an Application to Stereo Vision,” 1981, [paper record](https://www.ri.cmu.edu/publications/an-iterative-image-registration-technique-with-an-application-to-stereo-vision/)
- Fischler and Bolles, “Random Sample Consensus,” 1981, [DOI: 10.1145/358669.358692](https://doi.org/10.1145/358669.358692)
- Rublee et al., “ORB: An efficient alternative to SIFT or SURF,” 2011, [DOI: 10.1109/ICCV.2011.6126544](https://doi.org/10.1109/ICCV.2011.6126544)

## Author

**Lakshmish R. Kanchan**  
B.E. Artificial Intelligence and Machine Learning  
B.M.S. College of Engineering, Bengaluru  
GitHub: [laky-r-k](https://github.com/laky-r-k)

## Detailed Documentation

- [Architecture](docs/architecture.md) · [Simulation](docs/simulation.md) · [Algorithms](docs/algorithms.md)
- [ROS 2](docs/ros2.md) · [Experiments](docs/experiments.md) · [Installation](docs/installation.md) · [Troubleshooting](docs/troubleshooting.md)
