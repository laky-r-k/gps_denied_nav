#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/Desktop/PX4-Autopilot}"

# Locate custom Gazebo models and worlds
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/models:$PROJECT_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"

# Reuse PX4 Cessna airframe configuration
export PX4_SYS_AUTOSTART=4003
export PX4_SIM_MODEL=rc_cessna_camera
export PX4_GZ_WORLD=baylands
export PX4_SIMULATOR=gz

# Start PX4 SITL and Gazebo
cd "$PX4_DIR/build/px4_sitl_default"
exec ./bin/px4 -d
