# System Architecture

## Scope and boundaries

The repository has three related paths: PX4 flight control, an experimental ROS 2 navigation estimator, and a simulator-truth evaluation path. Gazebo is the shared simulation environment. The estimator publishes ROS 2 odometry but does not provide it to PX4.

```mermaid
flowchart TB
  subgraph FC[Flight-control pipeline]
    QGC[QGroundControl]
    PX4[PX4 SITL\nSYS_AUTOSTART 4003]
    Sim[Gazebo Sim 8 / Baylands]
    Model[rc_cessna_camera_0]
    QGC <-->|MAVLink| PX4
    PX4 <-->|PX4 Gazebo integration| Sim
    Sim --> Model
  end

  subgraph NAV[Experimental navigation pipeline]
    Bridge[ros_gz_bridge parameter_bridge]
    VO[visual_odometry]
    Fusion[sensor_fusion]
    Terrain[terrain_matching]
    Model -->|camera, IMU, pressure| Bridge
    Bridge -->|Image /nav/imu /nav/pressure| VO
    Bridge -->|Image /nav/imu /nav/pressure| Fusion
    Bridge -->|Image| Terrain
    VO -->|/vo/flow_px| Fusion
    Terrain -->|/terrain/centre| Fusion
    Fusion -->|/nav/odometry| ROS[ROS 2 consumers]
  end

  subgraph EVAL[Truth and evaluation]
    Truth[truth_reader]
    Eval[evaluation]
    Sim -->|Gazebo Transport dynamic_pose/info| Truth
    Truth -->|/survey/truth| Terrain
    Truth -->|/survey/truth| Eval
    Fusion -->|/nav/odometry| Eval
    Eval -->|/evaluation/horizontal_rmse_m| ROS
  end
```

The default launch enables the camera/IMU/pressure bridge, starts `visual_odometry` and `sensor_fusion`, and starts `evaluation` unless `evaluate:=false`. The estimator pipeline is passive with respect to flight control: it has no PX4 uORB, MAVLink, or external-vision publisher.

## Components and responsibilities

| Component | Responsibility | Boundary |
|---|---|---|
| `worlds/baylands.sdf` | Baylands world, physics, WGS84 ENU georeference and scene assets | Remote Fuel includes require network/cache availability |
| `models/rc_cessna_camera/model.sdf` | Aircraft geometry/dynamics plugins and sensors | PX4 Cessna airframe and Gazebo plugins must agree on control channels |
| `start_gazebo.sh` | Sources PX4 Gazebo environment, selects partition, starts server, spawns aircraft from plan-derived pose, starts GUI | Does not start PX4 or QGroundControl |
| `start_px4.sh` | Starts PX4 SITL against already-running Gazebo aircraft | Expects a PX4 checkout/build and matching partition/model name |
| `ros_gz_bridge` | Bridges image, IMU and fluid pressure from Gazebo to ROS 2 | No truth or navsat bridge configured here |
| ROS 2 navigation nodes | Experimental visual, inertial, pressure and terrain processing | No estimator feedback to PX4 |
| `truth_reader` | Subscribes directly to Gazebo dynamic-pose transport and emits aircraft pose | Used for map survey and evaluation only |
| `evaluation` | Interpolates truth around estimate timestamps and publishes running XY RMSE | Requires matching coordinate frame and overlapping simulation timestamps |

## Data flow and transport

`navigation.launch.py` maps the Gazebo camera topic `/cessna/camera/image_raw`, IMU sensor path `/world/baylands/model/rc_cessna_camera_0/link/base_link/sensor/imu_sensor/imu`, and pressure sensor path ending in `/air_pressure` to ROS 2 `sensor_msgs/msg/Image`, `sensor_msgs/msg/Imu` (`/nav/imu`), and `sensor_msgs/msg/FluidPressure` (`/nav/pressure`). The image keeps its `/cessna/camera/image_raw` topic. `ros_gz_bridge` uses Gazebo Transport on the Gazebo side and ROS 2 middleware on the ROS side.

`truth_reader` directly subscribes through Gazebo Transport to `/world/baylands/dynamic_pose/info`. It filters the dynamic-pose array by model name `rc_cessna_camera_0` and publishes `/survey/truth` as `geometry_msgs/msg/PoseStamped`. It is not a `ros_gz_bridge` mapping.

## Coordinate frames

- Baylands SDF declares WGS84 spherical coordinates and `world_frame_orientation=ENU`; the spawn helper expects a zero heading offset.
- `plan_pose.py` converts QGroundControl home and takeoff coordinates through WGS84 ECEF into local east/north coordinates. Gazebo model yaw is computed from the vector from plan home to the first global TAKEOFF item, with the helper's ENU-to-heading conversion.
- Gazebo model pose and `/survey/truth` use world coordinates. The truth reader labels the ROS frame `world`.
- `sensor_fusion` writes `/nav/odometry` with `header.frame_id=map` and `child_frame_id=base_link`; its initial XY comes from the plan-derived spawn profile, or zero if the file/parameters are changed.
- `visual_odometry` emits per-segment local frames named `vo_odom_N`; those origins reset after tracking interruption. Its output is not an absolute map trajectory.
- `terrain_matching` and fusion treat map observations as XY points in the `map` frame. Correct alignment depends on the initialization and reference survey conventions.

## Simulation lifecycle

```mermaid
sequenceDiagram
  participant User
  participant GZ as start_gazebo.sh
  participant Server as Gazebo server
  participant Plan as plan_pose.py + QGC plan
  participant PX4 as PX4 SITL
  participant QGC as QGroundControl
  participant ROS as ROS 2 launch
  User->>GZ: run script
  GZ->>Server: start Baylands server and wait for create/state services
  GZ->>Plan: calculate local ENU spawn pose from plan home and takeoff
  GZ->>Server: create rc_cessna_camera_0 and verify model pose
  GZ->>User: start GUI (focus request is optional)
  User->>Plan: manually run helper check mode to write spawn JSON
  User->>PX4: run start_px4.sh in separate terminal
  PX4->>Server: connect to existing model on matching GZ_PARTITION
  User->>QGC: connect, load plan, arm/start mission manually
  User->>ROS: build/source workspace and launch chosen estimator mode
  ROS->>Server: bridge sensor topics; truth reader may subscribe to dynamic pose
```

## Startup and operational constraints

1. Build PX4 SITL with the Gazebo integration and Cessna airframe expected by the scripts.
2. Run `scripts/start_gazebo.sh`; it spawns the model before PX4 starts and writes the validated spawn profile used by ROS launch.
3. Run `scripts/start_px4.sh` with the same `GZ_PARTITION` and `PX4_DIR` values. It unsets model-spawn variables to avoid requesting a second aircraft.
4. Run `python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0` after the model is spawned. The current Gazebo launcher does not call this check itself.
5. Start QGroundControl separately, load the `.plan`, and start the mission manually.
6. Start ROS 2 only after the Gazebo entities, spawn JSON and required topics are available.

Both startup scripts default to `GZ_PARTITION=gps_denied_sim_debug`. If overriding it, use the same value in both terminals and in the ROS launch environment. Do not use `scripts/run_sim.sh` together with the explicit Gazebo startup workflow: `run_sim.sh` configures PX4 to launch a model/world as part of PX4 startup rather than attach to the script-spawned model.

The QGC `.plan` file has two distinct effects: QGroundControl can upload it to PX4 as a mission, while `start_gazebo.sh` reads the file locally to choose the initial spawn XY and heading. The helper does not upload a mission to PX4.
