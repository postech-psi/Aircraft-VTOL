#!/usr/bin/env bash
# Historical build command for the shared PSI airframe.
exec bash "$(dirname "$0")/../../simulation/psi_1119/build.sh" "$@"
