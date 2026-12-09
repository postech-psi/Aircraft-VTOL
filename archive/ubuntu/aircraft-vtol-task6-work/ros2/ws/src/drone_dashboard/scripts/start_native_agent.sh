#!/usr/bin/env bash
set -euo pipefail

TRANSPORT="${1:-udp4}"
PORT="${2:-8888}"
VERBOSE="${3:-2}"
export LD_LIBRARY_PATH="${HOME}/.local/lib:${HOME}/.local/lib64:${LD_LIBRARY_PATH:-}"

if command -v MicroXRCEAgent >/dev/null 2>&1; then
  exec MicroXRCEAgent "${TRANSPORT}" -p "${PORT}" -v "${VERBOSE}"
fi
if [[ -x "${HOME}/.local/bin/MicroXRCEAgent" ]]; then
  exec "${HOME}/.local/bin/MicroXRCEAgent" "${TRANSPORT}" -p "${PORT}" -v "${VERBOSE}"
fi
if command -v ros2 >/dev/null 2>&1 && ros2 pkg prefix micro_ros_agent >/dev/null 2>&1; then
  exec ros2 run micro_ros_agent micro_ros_agent "${TRANSPORT}" --port "${PORT}"
fi

echo "[ERROR] Micro XRCE-DDS Agent was not found."
echo "[ERROR] Install it once with:"
echo "        bash $(dirname "$0")/install_native_agent.sh"
exit 127
