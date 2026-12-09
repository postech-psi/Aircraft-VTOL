#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
px4=${MINIMAL_PX4_DIR:-$HOME/.cache/psi-task6-minimal/PX4-Autopilot}
rev=85df8c2281c2466b30a121b22b0bf33dc69bcfe4
if [[ ! -e "$px4" ]]; then
    mkdir -p "$(dirname "$px4")"
    git clone https://github.com/PX4/PX4-Autopilot.git "$px4"
    git -C "$px4" checkout --detach "$rev"
    git -C "$px4" submodule update --init --recursive
fi
cd "$px4"
[[ $(git rev-parse HEAD) == "$rev" ]] || { echo "Expected PX4 $rev in $px4" >&2; exit 1; }
for patch in "$here/surfaceless.patch" "$here/gz_temperature.patch"; do
    if ! git apply --reverse --check "$patch" 2>/dev/null; then
        git apply --check "$patch"
        git apply "$patch"
    fi
done
make px4_sitl_default -j"${BUILD_JOBS:-8}"
install -m 644 "$here/10404_psi_task6" build/px4_sitl_default/etc/init.d-posix/airframes/

# Build the matching public message definitions once, independently of team ROS packages.
ros_ws="$HOME/.cache/psi-task6-minimal/ros2"
msgs_rev=a1045ec4feb6d709bdecaf3895f1d5b43a5dabb8
if [[ -z ${PX4_MSGS_SETUP:-} && ! -f "$ros_ws/install/px4_msgs/share/px4_msgs/package.bash" ]]; then
    mkdir -p "$ros_ws/src"
    if [[ ! -d "$ros_ws/src/px4_msgs" ]]; then
        git clone https://github.com/PX4/px4_msgs.git "$ros_ws/src/px4_msgs"
    fi
    git -C "$ros_ws/src/px4_msgs" checkout --detach "$msgs_rev"
    # shellcheck disable=SC1090,SC1091
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
    cd "$ros_ws"
    CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-6}" MAKEFLAGS="-j${BUILD_JOBS:-6}" \
        colcon build --packages-select px4_msgs --cmake-args -DBUILD_TESTING=OFF
fi
