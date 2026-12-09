#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="${1:-/home/seojin/drone_stack}"
cd "${PROJECT_ROOT}"
exec docker compose down
