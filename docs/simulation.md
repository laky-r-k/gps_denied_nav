# Simulation

## World

`worlds/baylands.sdf` defines a world named `baylands`, ODE physics with `max_step_size=0.004` s and update rate 250 Hz, gravity `(0, 0, -9.8)` m/s², magnetic field, and WGS84/ENU spherical coordinates at latitude 37.412173071650805°, longitude -121.998878727967°, elevation 38 m. It includes Baylands park and coast water from Gazebo Fuel. The world file is maintained in this repository; it is not a file under the PX4 checkout. A Fuel model may be fetched or resolved from Gazebo cache at launch.

## Aircraft model and dynamics

The model is `models/rc_cessna_camera/model.sdf` with `model.config` and local Collada meshes. It has `base_link`, a fixed airspeed sensor link, propulsion/propeller components and control surfaces. Its SDF plugins include Gazebo Sim lift/drag and joint-position systems for aerodynamic surfaces plus a motor model for the puller propeller. PX4 is configured by `start_px4.sh` with airframe autostart `4003`; actual dynamics/control compatibility depends on the PX4 checkout and Gazebo plugin versions in use.

### Sensors from SDF

| Sensor | Link | Rate | Parameters / topic |
|---|---|---:|---|
| IMU | `base_link` | 250 Hz | Gaussian angular-velocity noise stddev 0.0003394; linear-acceleration noise stddev 0.004 and dynamic-bias stddev 0.006 as configured per axis |
| NavSat | `base_link` | 30 Hz | Enabled sensor; not bridged by the ROS launch file |
| Air pressure | `base_link` | 50 Hz | Pressure noise stddev 0.01 in the SDF configuration |
| Magnetometer | `base_link` | 100 Hz | Per-axis stddev 3e-7 in the SDF comments/configuration; not bridged by ROS launch |
| Downward camera | `base_link` | 20 Hz | Pose `(0, 0, -0.05, 0, 1.570796, 0)`; horizontal FOV 1.570796 rad; 640 × 480, `R8G8B8`; near 0.1 m, far 2000 m; topic `/cessna/camera/image_raw` |
| Airspeed | `airspeed_link` | 30 Hz | Gaussian pressure noise stddev 0.01; not bridged by ROS launch |

The camera optical frame is modelled in source math with image top forward, image right to aircraft right and optical axis down, based on the fixed SDF rotation. No camera calibration file is present.

## Spawn and plan coordinate conversion

`start_gazebo.sh` starts a server with the Baylands world and creates `rc_cessna_camera_0` through `/world/baylands/create`. Before creation it calls `scripts/plan_pose.py spawn` with `missions/baylands_01/bayland.plan` and `worlds/baylands.sdf`.

The helper reads the plan's `mission.plannedHomePosition` and first supported global fixed-wing `TAKEOFF` item (MAVLink command 22). It converts both geographic points from WGS84 geodetic coordinates to ECEF and then local ENU relative to the Baylands SDF origin. Initial XY is plan home; yaw points from home toward the first TAKEOFF coordinate. Z defaults to `PLANE_SPAWN_Z=1` m unless overridden. The helper's `check` mode can wait for a settled pose, compare XY and heading against the computed target, and write `missions/baylands_01/.plan_spawn.json` for ROS launch. However, the current `start_gazebo.sh` calls only the helper's `spawn` mode and does not invoke `check`; the JSON is not generated automatically.

After the aircraft appears, run this command from the repository root to create the profile:

```bash
python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0
```

ROS launch reads that file for fusion initialization and will fail if it is missing or malformed. This is a startup pose calculation, not an upload to PX4.

Changing the plan affects the next `start_gazebo.sh` spawn because the script reads it each run. Restart Gazebo through the script after changing the plan; the launch helper rejects a second Baylands server in its partition. Then manually rerun the `plan_pose.py check` command so the JSON matches the new plan before launching ROS. The plan's waypoint list can separately be loaded in QGroundControl for PX4 to execute.

## PX4 and QGroundControl

`start_px4.sh` expects a built PX4 checkout (`PX4_DIR`, default `~/Desktop/PX4-Autopilot`) and runs its `build/px4_sitl_default/bin/px4`. It exports `PX4_SYS_AUTOSTART=4003`, `PX4_SIMULATOR=gz`, `PX4_GZ_STANDALONE=1`, `PX4_GZ_WORLD=baylands`, and `PX4_GZ_MODEL_NAME=rc_cessna_camera_0`; it clears model-spawn environment values so PX4 attaches to the existing aircraft. Both Gazebo and PX4 scripts default to `GZ_PARTITION=gps_denied_sim_debug`.

QGroundControl is not launched by a repository script. Open it separately after PX4, connect through the PX4 MAVLink endpoint, load `missions/baylands_01/bayland.plan`, and use the UI to arm/start. Verify QGroundControl readiness and PX4 preflight checks before attempting a mission. The simulation scripts do not bypass those requirements.

## Recommended lifecycle

Terminal 1:

```bash
cd /path/to/gps-denied_sim
PX4_DIR=/path/to/PX4-Autopilot ./scripts/start_gazebo.sh
```

Terminal 2:

```bash
cd /path/to/gps-denied_sim
PX4_DIR=/path/to/PX4-Autopilot ./scripts/start_px4.sh
```

Terminal 3: start QGroundControl and load/start the plan manually.

Terminal 4: source ROS 2 and the built workspace, then run the selected launch mode. For camera inspection use an additional `rqt_image_view` terminal. Launch mode and topic commands are documented in [ros2.md](ros2.md).

## Partition and process expectations

The Gazebo server and GUI are started by `start_gazebo.sh`; PX4 is a separate process. ROS launch also selects the same partition unless the environment overrides it. Gazebo tools only see peers in their matching `GZ_PARTITION`; shell sessions using different values may report missing topics or entities even while another Gazebo instance is running. Use `gz service -l` and `gz model -m rc_cessna_camera_0 --pose` from a shell with the expected partition to inspect the running world. Do not run `scripts/run_sim.sh` alongside this workflow because it configures PX4 to spawn/start the simulation differently.
