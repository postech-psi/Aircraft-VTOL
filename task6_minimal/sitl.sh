#!/usr/bin/env bash
# Named experiment presets; the shared simulator accepts arbitrary plan files.
set -eo pipefail
stage=${1:-task6}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(dirname "$here")
if [[ $# == 1 && -f "$1" ]]; then exec bash "$repo/simulation/run_flight.sh" "$1"; fi
if [[ $stage == all ]]; then
    shift
    for experiment in hover move task6 transition; do bash "$0" "$experiment" "$@"; done
    exit 0
fi
case $stage in
    hover|move|task6|transition) ;;
    *) echo "Usage: bash task6_minimal/sitl.sh {hover|move|task6|transition|all} [config.yaml]" >&2; exit 2 ;;
esac
config=$(realpath "${2:-$here/config.yaml}")
base=${SITL_RUNS:-$repo/out/task6_minimal}
mkdir -p "$base"
run=$(mktemp -d "$(realpath "$base")/$(date +%Y%m%d-%H%M%S)-$stage-XXXX")
export PYTHONPATH="$repo:${PYTHONPATH:-}"
python3 -m task6_minimal.mission "$stage" "$config" "$run"
flight_rc=0
SITL_RUN_DIR="$run" SITL_TIMEOUT="${SITL_TIMEOUT:-180}" bash "$repo/simulation/run_flight.sh" "$run/plan.yaml" || flight_rc=$?
if [[ -f "$run/events.jsonl" ]]; then python3 -m task6_minimal.evaluate "$run" "$stage"; fi
exit "$flight_rc"
