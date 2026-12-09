#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="${1:-/home/seojin/drone_stack}"
WORLD_NAME="${2:-psi_vtol_world}"
WORLD_LIBRARY="${3:-}"
GZ_PARTITION_NAME="${4:-psi-dashboard-native}"
OPEN_GUI="${5:-true}"
PX4_ROOT="${PROJECT_ROOT}/px4/PX4-Autopilot"
PX4_BUILD="${PX4_ROOT}/build/px4_sitl_default"
PX4_BINARY="${PX4_BUILD}/bin/px4"
PX4_WORK_DIR="${PX4_BUILD}/src/modules/simulation/gz_bridge"
PX4_RUNTIME_DIR="${PROJECT_ROOT}/.runtime/drone_dashboard/px4"
PX4_WORLD_DIR="${PX4_ROOT}/Tools/simulation/gz/worlds"
PX4_MODEL_DIR="${PX4_ROOT}/Tools/simulation/gz/models"
WORLD_SOURCE="${WORLD_LIBRARY}/${WORLD_NAME}.sdf"
WORLD_TARGET="${PX4_WORLD_DIR}/${WORLD_NAME}.sdf"

if [[ ! -f "${PX4_ROOT}/Makefile" ]]; then
  echo "[ERROR] PX4 source was not found at ${PX4_ROOT}."
  exit 2
fi
if [[ ! -x "${PX4_BINARY}" || ! -d "${PX4_BUILD}/etc" ]]; then
  echo "[ERROR] The existing PX4 SITL build is incomplete: ${PX4_BUILD}"
  echo "[ERROR] Build px4_sitl_default once before starting the dashboard stack."
  exit 2
fi
if [[ ! -f "${WORLD_SOURCE}" ]]; then
  echo "[ERROR] Gazebo world was not found: ${WORLD_SOURCE}"
  exit 2
fi
if ! command -v gz >/dev/null 2>&1; then
  echo "[ERROR] Gazebo Sim command 'gz' is not installed or not on PATH."
  exit 2
fi

mkdir -p "${PX4_WORLD_DIR}"
if [[ ! -f "${WORLD_TARGET}" ]] || ! cmp -s "${WORLD_SOURCE}" "${WORLD_TARGET}"; then
  install -m 0644 "${WORLD_SOURCE}" "${WORLD_TARGET}"
fi

if ! grep -q '/vtol/camera' "${PX4_MODEL_DIR}/standard_vtol/model.sdf" 2>/dev/null; then
  echo "[WARN] standard_vtol does not contain the /vtol/camera sensor patch."
  echo "[WARN] PX4 flight data will work, but the dashboard camera panel will stay empty."
fi

export GZ_PARTITION="${GZ_PARTITION_NAME}"
export PX4_GZ_WORLD="${WORLD_NAME}"
export PX4_GZ_STANDALONE=1
export GZ_SIM_RESOURCE_PATH="${PX4_MODEL_DIR}:${PX4_WORLD_DIR}:${PROJECT_ROOT}/px4_assets/models:${PROJECT_ROOT}/px4_assets/worlds:${GZ_SIM_RESOURCE_PATH:-}"

GZ_PID=""
PX4_PID=""
cleanup() {
  trap - EXIT INT TERM
  [[ -n "${PX4_PID}" ]] && kill "${PX4_PID}" 2>/dev/null || true
  [[ -n "${GZ_PID}" ]] && kill "${GZ_PID}" 2>/dev/null || true
  [[ -n "${PX4_PID}" ]] && wait "${PX4_PID}" 2>/dev/null || true
  [[ -n "${GZ_PID}" ]] && wait "${GZ_PID}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

GZ_ARGS=(-r -v 3)
if [[ "${OPEN_GUI,,}" != "true" ]]; then
  GZ_ARGS=(-s -r -v 3)
fi

echo "[INFO] Native simulation: world=${WORLD_NAME}, partition=${GZ_PARTITION_NAME}"
gz sim "${GZ_ARGS[@]}" "${WORLD_TARGET}" &
GZ_PID=$!

WORLD_READY=false
for _ in $(seq 1 60); do
  if ! kill -0 "${GZ_PID}" 2>/dev/null; then
    echo "[ERROR] Gazebo exited before the world became ready."
    exit 1
  fi
  SERVICE_LIST="$(timeout 5 gz service -l 2>/dev/null || true)"
  if grep -Fxq "/world/${WORLD_NAME}/create" <<< "${SERVICE_LIST}"; then
    WORLD_READY=true
    break
  fi
  sleep 1
done
if [[ "${WORLD_READY}" != "true" ]]; then
  echo "[ERROR] Gazebo world ${WORLD_NAME} did not become ready within 60 seconds."
  exit 1
fi

echo "[INFO] Gazebo is ready. Starting PX4 SITL standard_vtol."
(
  mkdir -p "${PX4_RUNTIME_DIR}"
  cd "${PX4_WORK_DIR}"
  export PX4_SIM_MODEL=gz_standard_vtol
  export GZ_IP=127.0.0.1
  "${PX4_BINARY}" \
    -d \
    -s "${PX4_BUILD}/etc/init.d-posix/rcS" \
    -i 0 \
    -w "${PX4_RUNTIME_DIR}" \
    "${PX4_BUILD}/etc"
) &
PX4_PID=$!
wait "${PX4_PID}"
