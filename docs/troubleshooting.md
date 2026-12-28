# Troubleshooting

Use the same `GZ_PARTITION` in every shell that queries or connects to the simulation. The project scripts default to `gps_denied_sim_debug`.

## Gazebo model does not spawn

1. Check the `start_gazebo.sh` output for the model-create reply and the subsequent model-pose verification.
2. Confirm the SDF and world files exist and the sourced PX4 `gz_env.sh` is for the intended PX4 build.
3. Check `gz service -l` for `/world/baylands/create` and `/world/baylands/state`, and `gz model -m rc_cessna_camera_0 --pose` for the entity.
4. Confirm `GZ_SIM_RESOURCE_PATH` includes this repository's `models` and `worlds` directories.
5. If the server is already running, stop/reuse it intentionally; the launcher rejects an existing Baylands create service to avoid ambiguous spawns.

## Gazebo partition mismatch

Symptoms include a running GUI with no model/topic visible from a different terminal. Print `echo "$GZ_PARTITION"` in Gazebo, PX4 and ROS shells. Export the same value before starting each process. Start Gazebo before PX4 and ROS.

## Multiple Gazebo server instances

Inspect processes with `pgrep -af 'gz sim'` and services with `gz service -l` under the expected partition. The launcher uses a per-user runtime lock and checks for an existing Baylands server. Stop the specific stale process/session before relaunching; avoid broad process kills if other Gazebo worlds are in use.

## Missing Gazebo sensor publishers / ROS bridge topics

Confirm the model has spawned, the corresponding SDF sensor is enabled, and Gazebo is running on the same partition. Then inspect Gazebo and ROS topics (`gz topic -l`, `ros2 topic list -t`, `ros2 topic info /nav/imu --verbose`). The launch bridge explicitly maps only camera, IMU and pressure. NavSat, magnetometer and airspeed being present in SDF does not make them ROS topics.

## PX4 sensor initialization failures

Check PX4's own sensor diagnostics and the Gazebo model connection. Verify the Cessna airframe / PX4 version matches the model's actuator and sensor conventions, and make sure PX4 connects to the existing model name and matching partition. The model has IMU/navsat/pressure/magnetometer/airspeed SDF sensors, but warnings about unsupported SDF metadata or plugins may need resolution in the relevant PX4/Gazebo setup. ROS estimator output is not used to satisfy PX4 preflight checks.

## Camera topic unavailable

Verify `/cessna/camera/image_raw` exists in `gz topic -l`, then check that `navigation.launch.py` started the bridge and that the camera has messages with `ros2 topic hz /cessna/camera/image_raw`. The configured SDF camera rate is 20 Hz. Use `ros2 topic info ... --verbose` for type/QoS evidence before changing any QoS settings.

## `ros_gz_bridge` cannot connect

Check that the installed `ros_gz_bridge` matches Gazebo Harmonic and that both processes use the intended Gazebo partition. Check the exact Gazebo sensor paths in `docs/ros2.md`; bridge logs should report the requested type conversion. The launch bridge is one-way Gazebo to ROS.

## CMake cache errors after moving the workspace

Colcon/CMake build artifacts can retain absolute source/build paths. From `ros2_ws`, remove only generated workspace directories (`build`, `install`, and `log`) if they are stale, then rebuild with the same sourced ROS distribution:

```bash
cd /path/to/gps-denied_sim/ros2_ws
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --packages-select gps_denied_nav
```

This cleanup command deletes generated build output under `ros2_ws`; do not use it if those directories contain files you need to preserve.

## Estimator waits or stops during initialization

`sensor_fusion` needs 500 stationary IMU samples and recent pressure before it calibrates. Keep the aircraft still during initialization. Check simulation timestamps and sensor rates. The node stops on invalid IMU data, time reversal, or an IMU gap above 100 ms; restart the node on the ground after resolving the source of the issue.

## IMU drift

Inertial position is obtained by integrating acceleration twice and is sensitive to bias and attitude errors. Confirm initial stationary calibration, sensor timestamp continuity, and coordinate convention. Compare against `/survey/truth` without using truth as a navigation input. A small RMSE observed in a short run would not establish longer-term accuracy.

## Optical-flow tracking loss

Inspect `/vo/tracking` and `/vo/tracks`. The node requires at least 20 detected/retained tracks, a minimum RANSAC inlier count/fraction, wide spatial coverage and scale close to one; timestamp gaps over 0.25 s reset the image reference. Low texture, blur, large motion, changing scale, or image conversion errors can trigger a reset. After a reset, `/vo/odometry` starts a new `vo_odom_N` local frame.

## Spawn profile missing or stale

ROS launch reads `missions/baylands_01/.plan_spawn.json` for fusion's initial XY, but the current `start_gazebo.sh` does not create it. After spawning, run `python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0`. If launch cannot find the profile, check that command's result and the path shown by the `spawn_file` launch argument.
