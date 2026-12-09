#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="${1:-/home/seojin/drone_stack}"
SOURCE_DIR="${PROJECT_ROOT}/microxrce-agent/native-agent"
BUILD_DIR="${SOURCE_DIR}/build"
INSTALL_PREFIX="${HOME}/.local"

if [[ -x "${INSTALL_PREFIX}/bin/MicroXRCEAgent" ]]; then
  echo "[INFO] MicroXRCEAgent is already installed at ${INSTALL_PREFIX}/bin/MicroXRCEAgent"
  exit 0
fi

mkdir -p "$(dirname "${SOURCE_DIR}")"
if [[ ! -d "${SOURCE_DIR}/.git" ]]; then
  git clone --branch v2.4.3 --depth 1 \
    https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${SOURCE_DIR}"
fi

cmake -S "${SOURCE_DIR}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}"
cmake --build "${BUILD_DIR}" --parallel 2
cmake --install "${BUILD_DIR}"

echo "[INFO] Installed ${INSTALL_PREFIX}/bin/MicroXRCEAgent"
