#!/usr/bin/env bash
set -euo pipefail

TOPIC="${1:-/mission/start}"
COMMAND="${2:-START}"
TIMEOUT_S="${3:-120}"
READY_TOPIC="${4:-/fmu/out/vehicle_status_v1}"

find_ready_vehicle_topic() {
  local topics candidate
  topics="$(ros2 topic list 2>/dev/null || true)"
  if grep -Fxq "${READY_TOPIC}" <<< "${topics}"; then
    printf '%s' "${READY_TOPIC}"
    return 0
  fi

  while IFS= read -r candidate; do
    if [[ "${candidate}" =~ ^${READY_TOPIC}_v[0-9]+$ ]]; then
      printf '%s' "${candidate}"
      return 0
    fi
  done <<< "${topics}"
  return 1
}

for ((second = 0; second < TIMEOUT_S; second++)); do
  mission_ready=false
  vehicle_ready=false
  MISSION_INFO="$(ros2 topic info "${TOPIC}" 2>/dev/null || true)"
  if grep -Eq 'Subscription count: [1-9][0-9]*' <<< "${MISSION_INFO}"; then
    mission_ready=true
  fi
  RESOLVED_READY_TOPIC="$(find_ready_vehicle_topic || true)"
  VEHICLE_INFO="$(ros2 topic info "${RESOLVED_READY_TOPIC}" 2>/dev/null || true)"
  if [[ -z "${READY_TOPIC}" ]] || [[ -n "${RESOLVED_READY_TOPIC}" ]] && \
    grep -Eq 'Publisher count: [1-9][0-9]*' <<< "${VEHICLE_INFO}"; then
    vehicle_ready=true
  fi
  if [[ "${mission_ready}" == "true" && "${vehicle_ready}" == "true" ]]; then
    echo "[INFO] Mission subscriber and ${RESOLVED_READY_TOPIC} are ready."
    echo "[INFO] Sending ${COMMAND} on ${TOPIC}."
    exec ros2 topic pub --once "${TOPIC}" std_msgs/msg/String "{data: '${COMMAND}'}"
  fi
  sleep 1
done

echo "[ERROR] Timed out waiting for ${TOPIC} and vehicle telemetry on ${READY_TOPIC}."
exit 1
