#!/usr/bin/env bash
# ROS setup scripts are selected from the installed distribution and message workspace.
# shellcheck disable=SC1090,SC1091
set -eo pipefail

# Invoked by the EXIT trap, including timeout and interrupt paths.
# shellcheck disable=SC2317
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    wait || true
}

[[ $# == 1 ]] || { echo "Usage: bash simulation/run_flight.sh PLAN.yaml" >&2; exit 2; }
repo=$(cd "$(dirname "$0")/.." && pwd)
plan=$(realpath "$1")
profile=${SITL_PROFILE_DIR:-$repo/simulation/psi_1119}
profile=$(realpath "$profile")
profile_params=${SITL_TRANSITION_DEFAULTS:-$repo/psi_vtol/airframes/${profile##*/}.yaml}
profile_params=$(realpath -m "$profile_params")
px4=${MINIMAL_PX4_DIR:-$HOME/.cache/psi-task6-minimal/PX4-Autopilot}
build="$px4/build/px4_sitl_default"
exec 9>"/tmp/psi-task6-minimal-$UID.lock"
flock -n 9 || { echo "The PX4 flight simulation is already running" >&2; exit 1; }
export GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:$GZ_CONFIG_PATH}"
bash "$profile/build.sh"
export PYTHONPATH="$repo:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
export PX4_UXRCE_DDS_NS=psi_test PX4_UXRCE_DDS_PORT=8974
export GZ_SIM_RESOURCE_PATH="$profile:$px4/Tools/simulation/gz/models"
export PX4_SYS_AUTOSTART=${PX4_SYS_AUTOSTART:-10404} PX4_SIM_MODEL=${PX4_SIM_MODEL:-gz_standard_vtol}
export PX4_GZ_WORLD=${PX4_GZ_WORLD:-psi_vtol_world} PX4_GZ_MODEL_NAME=${PX4_GZ_MODEL_NAME:-psi_reality_vtol_no_control_surfaces}
export PX4_GZ_STANDALONE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ -n ${SITL_RUN_DIR:-} ]]; then
    run=$(realpath "$SITL_RUN_DIR")
else
    base=${SITL_RUNS:-$repo/out/flights}
    mkdir -p "$base"
    run=$(mktemp -d "$(realpath "$base")/$(date +%Y%m%d-%H%M%S)-flight-XXXX")
fi
echo "Run directory: $run"
cd "$run"
if [[ -e log || -e events.jsonl || -e px4.log || -e transition.params ]]; then
    echo "Run directory already contains flight data: $run" >&2; exit 1
fi
export GZ_PARTITION="psi_minimal_${run##*/}"
if "$build/bin/px4-commander" --instance 6 status >/dev/null 2>&1; then
    echo "PX4 instance 6 is in use" >&2; exit 1
fi
python3 - "$plan" "$run/plan.yaml" "$profile_params" <<'PY'
import sys
from pathlib import Path
import yaml
from psi_vtol.flight.plan import Plan
source, snapshot, profile = map(Path, sys.argv[1:])
data = yaml.safe_load(source.read_text(encoding="utf-8"))
plan = Plan.parse(data, source.stem, px4_defaults=profile)
data["name"] = plan.name
if plan.px4:
    data["transition_px4"] = plan.px4
    with open("transition.params", "w") as params:
        for name, value in plan.px4.items():
            print(name, value, file=params)
snapshot.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
PY
unset PSI_TRANSITION_PARAMS
if [[ -f transition.params ]]; then export PSI_TRANSITION_PARAMS="$run/transition.params"; fi
pids=()
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid gz sim -s -r --headless-rendering "$profile/$PX4_GZ_WORLD.sdf" > gazebo.log 2>&1 &
pids+=($!)
for i in {1..45}; do
    if gz service -l | grep -Fx "/world/$PX4_GZ_WORLD/create" >/dev/null; then break; fi
    kill -0 "${pids[0]}" || { cat gazebo.log >&2; exit 1; }
    [[ $i != 45 ]] || { echo "Gazebo world did not start; see $run/gazebo.log" >&2; exit 1; }
    sleep 0.4
done
setsid MicroXRCEAgent udp4 -p "$PX4_UXRCE_DDS_PORT" > xrce.log 2>&1 &
pids+=($!)
setsid "$build/bin/px4" -i 6 -w "$run" -d "$build/etc" > px4.log 2>&1 &
pids+=($!)
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "${PX4_MSGS_SETUP:-$HOME/.cache/psi-task6-minimal/ros2/install/local_setup.bash}"
timeout "${SITL_TIMEOUT:-0}" python3 -m psi_vtol.flight.px4_io "$run/plan.yaml" \
    --ros-args -r __ns:=/psi_test 2> >(tee mission.log >&2) | tee events.jsonl && mission_rc=0 || mission_rc=$?
if "$build/bin/px4-shutdown" --instance 6 >/dev/null 2>&1; then wait "${pids[2]}" || true; fi
python3 -m psi_vtol.flight.evaluate "$run"
exit "$mission_rc"
