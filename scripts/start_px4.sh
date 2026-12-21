
#!/usr/bin/env bash
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/Desktop/PX4-Autopilot}"

# Match the dedicated Gazebo partition configured by start_gazebo.sh.
export GZ_PARTITION="${GZ_PARTITION:-gps_denied_sim_debug}"

# Use existing PX4 Cessna flight-control configuration.
export PX4_SYS_AUTOSTART=4003
export PX4_SIMULATOR=gz

# Gazebo is already running independently.
export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD=baylands

# Connect to the aircraft already spawned in Gazebo.
export PX4_GZ_MODEL_NAME=rc_cessna_camera_0

# Do not request PX4 to spawn another model.
unset PX4_SIM_MODEL
unset PX4_GZ_MODEL

cd "$PX4_DIR/build/px4_sitl_default"

exec ./bin/px4 -d
