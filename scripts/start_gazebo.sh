#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/Desktop/PX4-Autopilot}"

# Keep this simulator isolated from any other Gazebo instance on the machine.
# start_px4.sh uses the same partition so the bridge connects to this world.
export GZ_PARTITION="${GZ_PARTITION:-gps_denied_sim_debug}"

MODEL_FILE="$PROJECT_DIR/models/rc_cessna_camera/model.sdf"
WORLD_FILE="$PROJECT_DIR/worlds/baylands.sdf"

# PX4 spawns at the world origin in Baylands (the park is offset around it).
# Override these values if using a different world or runway location.
SPAWN_X="${PLANE_SPAWN_X:-0}"
SPAWN_Y="${PLANE_SPAWN_Y:-0}"
SPAWN_Z="${PLANE_SPAWN_Z:-1}"

export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/models:$PROJECT_DIR/worlds:$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

# Load PX4's Gazebo environment. It points Gazebo at PX4's server.config,
# which loads the IMU, NavSat, magnetometer, air pressure and airspeed systems.
GZ_ENV="$PX4_DIR/build/px4_sitl_default/gz_env.sh"
[[ -f "$GZ_ENV" ]] || GZ_ENV="$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
if [[ ! -f "$GZ_ENV" ]]; then
    echo "gz_env.sh not found; build PX4 first (make px4_sitl)"
    exit 1
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
source "$GZ_ENV"

if [[ ! -f "$MODEL_FILE" || ! -f "$WORLD_FILE" ]]; then
    echo "Model or world SDF not found"
    exit 1
fi

# Launch Gazebo, including its graphical interface.
gz sim -r -v 2 "$WORLD_FILE" &
GZ_PID=$!

cleanup() {
    kill "$GZ_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Wait until the world creation service becomes available.
echo "Waiting for Baylands..."
until gz service -l | grep -qx '/world/baylands/create'; do
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo exited unexpectedly"
        exit 1
    fi
    sleep 1
done

# Spawn the aircraft from OUR repository.
echo "Spawning rc_cessna_camera_0..."

gz service \
    -s /world/baylands/create \
    --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean \
    --timeout 30000 \
    --req "sdf_filename: \"$MODEL_FILE\", name: \"rc_cessna_camera_0\", allow_renaming: false, pose: {position: {x: $SPAWN_X, y: $SPAWN_Y, z: $SPAWN_Z}}"

echo "Gazebo model spawn request completed."

# The create service can return success before the GUI's Entity Tree refreshes.
# Verify that the server's scene graph contains the requested model.
SCENE_GRAPH=""
for _ in {1..10}; do
    SCENE_GRAPH="$(gz service \
        -s /world/baylands/scene/graph \
        --reqtype gz.msgs.Empty \
        --reptype gz.msgs.StringMsg \
        --timeout 5000 \
        --req '' 2>/dev/null || true)"
    if grep -q 'rc_cessna_camera_0' <<<"$SCENE_GRAPH"; then
        echo "Verified: rc_cessna_camera_0 is present in the Baylands scene graph."
        break
    fi
    sleep 1
done

if ! grep -q 'rc_cessna_camera_0' <<<"$SCENE_GRAPH"; then
    echo "ERROR: Gazebo accepted the spawn request but the plane is missing from the Baylands scene graph."
    echo "$SCENE_GRAPH"
    exit 1
fi

# The Baylands park (and therefore the aircraft) is offset from the world's
# origin. Allow the GUI to receive the scene update before asking it to focus.
sleep 3
# Move the GUI camera to the aircraft so it is visible immediately.
GUI_SERVICES="$(gz service -l)"
if grep -qx '/gui/move_to/model' <<<"$GUI_SERVICES"; then
    gz service \
        -s /gui/move_to/model \
        --reqtype gz.msgs.GUICamera \
        --reptype gz.msgs.Boolean \
        --timeout 5000 \
        --req 'name: "rc_cessna_camera_0", pose: {position: {z: 5}, orientation: {x: 0, y: 0, z: -1, w: 0}}, projection_type: "orbit"' \
        || echo "Camera auto-focus failed; right-click rc_cessna_camera_0 in the Entity Tree and choose Move to."
elif grep -qx '/gui/move_to' <<<"$GUI_SERVICES"; then
    gz service \
        -s /gui/move_to \
        --timeout 5000 \
        --req 'data: "rc_cessna_camera_0::base_link::base_link_visual"' \
        || echo "Camera auto-focus failed; right-click rc_cessna_camera_0 in the Entity Tree and choose Move to."
else
    echo "Camera focus service unavailable; right-click rc_cessna_camera_0 in the Entity Tree and choose Move to."
fi

wait "$GZ_PID"
