#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
px4="${PX4_DIR:-$HOME/Desktop/PX4-Autopilot}"
model="$root/models/rc_cessna_camera/model.sdf"
world="$root/worlds/baylands.sdf"
name=rc_cessna_camera_0
export GZ_PARTITION="${GZ_PARTITION:-gps_denied_sim_debug}"
fail() { echo "ERROR: $*" >&2; exit 1; }
envfile="$px4/build/px4_sitl_default/gz_env.sh"
[[ -f "$envfile" ]] || envfile="$px4/build/px4_sitl_default/rootfs/gz_env.sh"
for f in "$envfile" "$model" "$world"; do
    [[ -r "$f" ]] || fail "Cannot read $f"
done
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
source "$envfile"
export GZ_SIM_RESOURCE_PATH="$root/models:$root/worlds:$px4/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH"
echo "Gazebo partition: $GZ_PARTITION"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/baylands-$UID-${GZ_PARTITION//\//_}.lock"
flock -n 9 || fail "Launcher already running in this partition"
services="$(timeout 8 gz service -l)" || fail "Cannot query Gazebo services"
if grep -Fxq '/world/baylands/create' <<<"$services"; then
    fail "Baylands already running. Stop the previous server first."
fi

server=''
gui=''
cleanup() {
    trap - EXIT
    trap '' INT TERM
    local pid
    for pid in "$gui" "$server"; do
        [[ -n "$pid" ]] || continue
        kill -TERM "$pid" 2>/dev/null || true
    done
    for pid in "$gui" "$server"; do
        [[ -n "$pid" ]] || continue
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Starting Baylands server..."
gz sim -s -r -v 2 "$world" 9>&- &
server=$!
deadline=$((SECONDS+120))
while true; do
    kill -0 "$server" 2>/dev/null || fail "Server exited during startup"
    services="$(timeout 5 gz service -l || true)"
    if grep -Fxq '/world/baylands/create' <<<"$services" &&
       grep -Fxq '/world/baylands/state' <<<"$services"; then
        break
    fi
    (( SECONDS < deadline )) || fail "Missing create or state service. Check UserCommands and SceneBroadcaster."
    sleep 0.5
done

plan="$root/missions/baylands_01/bayland.plan"
helper="$root/scripts/plan_pose.py"

pose_values="$(python3 "$helper" spawn "$plan" "$world" /dev/null)" \
    || fail "Cannot calculate mission spawn pose"

read -r x y z heading qz qw <<<"$pose_values"

echo "Spawning $name at ($x, $y, $z) heading $heading deg"

reply="$(gz service -s /world/baylands/create \
    --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 30000 \
    --req "sdf_filename: \"$model\", name: \"$name\", allow_renaming: false, pose: {position: {x: $x, y: $y, z: $z}, orientation: {x: 0, y: 0, z: $qz, w: $qw}}")" || fail "Create request failed: $reply"

grep -Eq 'data:[[:space:]]*true' <<<"$reply" || fail "No positive create reply: $reply"
# The request may be queued. Require a readable model pose before starting the GUI.
deadline=$((SECONDS+45))
while true; do
    kill -0 "$server" 2>/dev/null || fail "Server exited while spawning"
    if pose="$(timeout 6 gz model -m "$name" --pose 2>&1)" &&
       grep -Fq "Name: $name" <<<"$pose" && grep -Fq 'Pose [' <<<"$pose"; then
        break
    fi
    (( SECONDS < deadline )) || fail "No model pose. Last query: $pose"
    sleep 0.5
done
echo "Verified $name on server. Starting GUI."
gz sim -g -v 2 9>&- &
gui=$!

# Camera focus is optional and independent of entity creation.
deadline=$((SECONDS+25))
focused=false
while (( SECONDS < deadline )); do
    kill -0 "$gui" 2>/dev/null && kill -0 "$server" 2>/dev/null || break
    services="$(timeout 4 gz service -l || true)"
    if grep -Fxq '/gui/move_to/model' <<<"$services"; then
        service=/gui/move_to/model
        type=gz.msgs.GUICamera
        request="name: \"$name\", pose: {position: {z: 5}, orientation: {z: -1, w: 0}}, projection_type: \"orbit\""
    elif grep -Fxq '/gui/move_to' <<<"$services"; then
        service=/gui/move_to
        type=gz.msgs.StringMsg
        request="data: \"$name\""
    else
        sleep 0.5
        continue
    fi
    if result="$(gz service -s "$service" --reqtype "$type" --reptype gz.msgs.Boolean --timeout 2000 --req "$request")" &&
       grep -Eq 'data:[[:space:]]*true' <<<"$result"; then
        focused=true
        break
    fi
    sleep 1
done
$focused || echo "Auto-focus unavailable. Use Move to in the Entity Tree." >&2
wait -n "$server" "$gui"
