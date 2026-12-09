#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="${1:-/home/seojin/drone_stack}"
COMPUTE_MODE="${2:-auto}"
WORLD_NAME="${3:-psi_vtol_world}"
WORLD_LIBRARY="${4:-}"

if [[ ! -x "${PROJECT_ROOT}/start.sh" ]]; then
  echo "[ERROR] start.sh was not found under ${PROJECT_ROOT}"
  exit 2
fi

if [[ -n "${WORLD_LIBRARY}" && -f "${WORLD_LIBRARY}/${WORLD_NAME}.sdf" ]]; then
  mkdir -p "${PROJECT_ROOT}/px4_assets/worlds"
  install -m 0644 "${WORLD_LIBRARY}/${WORLD_NAME}.sdf" "${PROJECT_ROOT}/px4_assets/worlds/${WORLD_NAME}.sdf"
  echo "[INFO] Selected dashboard world: ${WORLD_NAME}"
fi

export PX4_GZ_WORLD="${WORLD_NAME}"
cd "${PROJECT_ROOT}"
exec ./start.sh "${COMPUTE_MODE}"
