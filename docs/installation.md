# Installation

## Expected environment

The ROS package source comments and the project configuration target ROS 2 Humble with Gazebo Harmonic / Gazebo Sim 8. ROS 2 Humble's standard Ubuntu target is 22.04, but the repository does not pin or detect an Ubuntu release, PX4 commit, QGroundControl release, or exact package versions. Treat these as compatibility requirements, not a recorded reproducible machine image.

Required components:

- ROS 2 Humble, `ament_cmake`, `colcon`, `launch`, `launch_ros`.
- Gazebo Harmonic / Gazebo Sim 8 and matching Gazebo Transport 13 / Gazebo Messages 10 development libraries.
- `ros_gz_bridge` compatible with the installed Gazebo version.
- C++17 compiler, CMake, Eigen3, OpenCV 4, `cv_bridge`, `rclcpp`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`.
- Python 3 standard library (used by `plan_pose.py` and launch).
- A separately cloned and built PX4-Autopilot checkout with Gazebo support and the Cessna airframe expected by `PX4_SYS_AUTOSTART=4003`.
- QGroundControl installed separately for manual plan upload and mission execution.

Official setup references: [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation.html), [Gazebo Harmonic install](https://gazebosim.org/docs/harmonic/install/), and [PX4 Gazebo setup](https://docs.px4.io/main/en/sim_gazebo_gz/).

## Install ROS and Gazebo dependencies

Install ROS 2 Humble and Gazebo Harmonic using their official instructions for the chosen Ubuntu environment. Humble's default ROS repository pairing is Gazebo Fortress; using Harmonic requires the Gazebo Harmonic/Humble package pairing (the documented `ros-humble-ros-gzharmonic` package) or a compatible source build. The non-default packages can conflict with Humble's default `ros-humble-ros-gz*` packages, so do not mix the two pairings. Ensure `ros_gz_bridge`, `gz sim`, `gz-transport13`, and `gz-msgs10` are from one mutually compatible setup. The package uses Gazebo Transport directly in `truth_reader`; installing only ROS messages is not sufficient. See the official [Gazebo ROS pairing guidance](https://gazebosim.org/docs/harmonic/ros_installation/).

With ROS sourced, resolve ROS package dependencies from the repository workspace:

```bash
cd /path/to/gps-denied_sim/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

The manifest includes `rclcpp`, sensor/geometry/navigation/std messages, `cv_bridge`, OpenCV, Eigen, and the bridge/launch runtime dependencies. CMake additionally discovers Gazebo Transport 13 and Gazebo Messages 10.

## PX4 checkout

Build PX4 SITL following the official PX4 setup guide for the revision you use. The scripts expect the binary at:

```text
$PX4_DIR/build/px4_sitl_default/bin/px4
```

The default `PX4_DIR` is `~/Desktop/PX4-Autopilot`; set it to your checkout if needed. `start_gazebo.sh` also sources `build/px4_sitl_default/gz_env.sh`, with a fallback to `build/px4_sitl_default/rootfs/gz_env.sh`, and uses Gazebo model/plugin paths from the PX4 checkout. Confirm the expected files exist before starting.

## Build this ROS workspace

```bash
source /opt/ros/humble/setup.bash
cd /path/to/gps-denied_sim/ros2_ws
colcon build --packages-select gps_denied_nav
source install/setup.bash
```

The CMake target uses C++17 for navigation executables and installs `navigation.launch.py`. Tests are declared when `BUILD_TESTING` is enabled. This package does not define a repository-level dependency lockfile or pinned toolchain.

## Environment and startup

Open separate terminals and source `/opt/ros/humble/setup.bash` where ROS commands are used. Set `PX4_DIR` consistently for Gazebo and PX4 if using a non-default checkout. Both scripts default to the same dedicated Gazebo partition; if setting `GZ_PARTITION`, export the same value in each relevant terminal.

```bash
cd /path/to/gps-denied_sim
PX4_DIR=/path/to/PX4-Autopilot ./scripts/start_gazebo.sh
```

In a second terminal:

```bash
cd /path/to/gps-denied_sim
PX4_DIR=/path/to/PX4-Autopilot ./scripts/start_px4.sh
```

Then start QGroundControl separately, load `missions/baylands_01/bayland.plan`, and start the mission from its UI. For ROS navigation, in a third terminal:

```bash
source /opt/ros/humble/setup.bash
source /path/to/gps-denied_sim/ros2_ws/install/setup.bash
ros2 launch gps_denied_nav navigation.launch.py mode:=local
```

After Gazebo spawns the aircraft, manually generate the required fusion profile because the current Gazebo script does not invoke the helper's check mode:

```bash
python3 scripts/plan_pose.py check missions/baylands_01/bayland.plan worlds/baylands.sdf missions/baylands_01/.plan_spawn.json rc_cessna_camera_0
```

ROS launch reads that file for initial XY. After changing the plan, restart Gazebo and rerun this command before launching navigation.

## Optional ROS tools

`rqt_image_view`, `rqt_graph`, and topic inspection are useful diagnostics but are not launch dependencies. Install their ROS Humble packages as needed, then use the commands in [ros2.md](ros2.md).
