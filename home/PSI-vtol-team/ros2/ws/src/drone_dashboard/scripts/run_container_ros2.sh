#!/usr/bin/env bash
set -euo pipefail

CONTAINER="${1:?container name is required}"
shift

printf -v COMMAND '%q ' "$@"
exec docker exec -i "${CONTAINER}" bash -lc \
  "source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && exec ${COMMAND}"
