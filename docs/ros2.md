# ROS 2 Navigation

Package: `gps_denied_nav` (`ament_cmake`). The launch source is `ros2_ws/src/gps_denied_nav/launch/navigation.launch.py`; actual topics and algorithms are described below.

## Nodes and interfaces

| Node / executable | Subscribed topics (type) | Published topics (type) | Notes |
|---|---|---|---|
| `cam_reader` | `/cessna/camera/image_raw` (`sensor_msgs/msg/Image`) | — | Logs image dimensions; not started by `navigation.launch.py` |
| `visual_odometry` | Parameter `image_topic`, default `/cessna/camera/image_raw` (`Image`) | `/vo/tracks` (`Image`), `/vo/flow_px` (`geometry_msgs/msg/Vector3Stamped`), `/vo/odometry` (`nav_msgs/msg/Odometry`), `/vo/tracking` (`std_msgs/msg/Bool`) | Emits metric odometry only when `height_agl_m > 0`; `hfov_deg` defaults to 90 |
| `sensor_fusion` | `/nav/imu` (`sensor_msgs/msg/Imu`), `/nav/pressure` (`sensor_msgs/msg/FluidPressure`), `/vo/flow_px` (`Vector3Stamped`), `/terrain/centre` (`geometry_msgs/msg/PointStamped`) | `/nav/odometry` (`Odometry`) | Parameters `start_x`, `start_y` seed horizontal position |
| `gpsdeniednav` (ROS node name `imu_dead_reckoning`) | Default Gazebo IMU path (remapped in baseline mode) (`Imu`) | `/nav/odometry` (`Odometry`) | Optional baseline, disabled by default; shares output name/topic with fusion if run together |
| `terrain_matching` | `/cessna/camera/image_raw` (`Image`); in survey mode `/survey/truth` (`PoseStamped`) | In test mode `/terrain/centre` (`PointStamped`) | `survey` bool and `map_dir` string parameters |
| `truth_reader` | Gazebo Transport `/world/baylands/dynamic_pose/info` (`gz.msgs.Pose_V`) | `/survey/truth` (`geometry_msgs/msg/PoseStamped`) | `model` parameter defaults to `rc_cessna_camera_0` |
| `evaluation` | `/survey/truth` (`PoseStamped`), `/nav/odometry` (`Odometry`) | `/evaluation/horizontal_rmse_m` (`std_msgs/msg/Float64`) | Running metric; no file logging |

## Gazebo bridge

When `bridge:=true` (default), launch starts `ros_gz_bridge/parameter_bridge` for:

| Gazebo topic | ROS topic | Direction | Types |
|---|---|---|---|
| `/cessna/camera/image_raw` | `/cessna/camera/image_raw` | Gazebo → ROS | `gz.msgs.Image` → `sensor_msgs/msg/Image` |
| `/world/baylands/model/rc_cessna_camera_0/link/base_link/sensor/imu_sensor/imu` | `/nav/imu` | Gazebo → ROS | `gz.msgs.IMU` → `sensor_msgs/msg/Imu` |
| `/world/baylands/model/rc_cessna_camera_0/link/base_link/sensor/air_pressure_sensor/air_pressure` | `/nav/pressure` | Gazebo → ROS | `gz.msgs.FluidPressure` → `sensor_msgs/msg/FluidPressure` |

No navsat, magnetometer, airspeed, dynamic-pose truth, or PX4 estimate bridge is declared in this launch file. `truth_reader` subscribes to Gazebo Transport directly.

## Modes and launch arguments

Run `ros2 launch gps_denied_nav navigation.launch.py mode:=MODE [argument:=value ...]`.

| Argument | Default | Behavior |
|---|---|---|
| `mode` | `local` | One of `local`, `survey`, `test`. All modes start visual odometry and fusion. `survey` starts terrain matching in survey mode and truth; `test` starts terrain matching in map-test mode; `local` omits terrain matching. |
| `spawn_file` | Repository `missions/baylands_01/.plan_spawn.json` when found, otherwise CWD-relative path | Required JSON with `east_m` and `north_m`. `start_gazebo.sh` currently does not write it; generate it manually with `python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0` after spawn. |
| `map_dir` | `~/Desktop/gps-denied_sim/maps/baylands` | Survey output or map-test input directory. `survey` refuses an existing `index.txt`; `test` requires a nonempty one. |
| `baseline` | `false` | If true, starts `gpsdeniednav` in addition to fusion, remapping its legacy default-world IMU subscription to `/nav/imu`. Both nodes publish `/nav/odometry`, so treat it as an isolated comparison rather than a combined estimate. |
| `bridge` | `true` | Starts the three Gazebo → ROS mappings above. Set false only if equivalent ROS topics are supplied another way. |
| `evaluate` | `true` | Starts `truth_reader` and `evaluation`. Survey always starts truth regardless of this argument. |

Example local run:

```bash
source /opt/ros/humble/setup.bash
source /path/to/gps-denied_sim/ros2_ws/install/setup.bash
ros2 launch gps_denied_nav navigation.launch.py mode:=local
```

Survey a new map directory while a mission is producing camera motion:

```bash
ros2 launch gps_denied_nav navigation.launch.py mode:=survey map_dir:=/path/to/new_baylands_map
```

Then run map-assisted mode using the completed directory:

```bash
ros2 launch gps_denied_nav navigation.launch.py mode:=test map_dir:=/path/to/new_baylands_map
```

Survey and test are source-implemented workflows, not evidence of successful map localization. Survey needs the named model's Gazebo dynamic-pose stream and camera images. Map-test needs survey output from compatible camera geometry/scene and a working bridge.

## QoS and timing behavior

- The bridge is configured through the `parameter_bridge` default QoS behavior; no explicit QoS overrides are set in launch.
- `cam_reader` and `visual_odometry` subscribe using sensor-data QoS; visual odometry keeps the last two images.
- `terrain_matching` subscribes with sensor-data QoS and depth 1, throttling processing to at most one image every 0.45 simulation seconds.
- Fusion uses sensor-data QoS depth 100 for IMU and pressure; flow depth 20 and terrain-fix depth 10.
- Truth uses depth 30; evaluation truth and estimate subscriptions use depths 100 and 50.
- Fusion time-orders a 0.5 s pending window. Its calibration and freshness gates can prevent output when sensors are missing or timestamps are inconsistent.

## Inspecting topics and rates

```bash
ros2 topic list -t
ros2 topic info /cessna/camera/image_raw --verbose
ros2 topic hz /cessna/camera/image_raw
ros2 topic hz /nav/imu
ros2 topic hz /nav/pressure
ros2 topic echo /vo/tracking
ros2 topic echo /vo/flow_px
ros2 topic echo /nav/odometry
ros2 topic echo /terrain/centre
ros2 topic echo /evaluation/horizontal_rmse_m
```

The ROS graph can be viewed with `rqt_graph` when installed. For a standalone image viewer, install/use `rqt_image_view` and select `/cessna/camera/image_raw` or `/vo/tracks`.

## Coordinate and feedback boundary

`/nav/odometry` is published in a frame named `map`, initialized from the plan-derived spawn XY, and contains the fusion estimate. `truth_reader` labels simulator pose as `world`. The source does not transform `/survey/truth` to `map`; current startup and evaluation therefore rely on the coordinates having a compatible origin. `/vo/odometry` uses resettable `vo_odom_N` frames and is not the fusion output. No topic from the estimator is sent to PX4.
