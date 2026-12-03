#!/bin/bash
# Mission 4 dry run against the fake PX4, inside the Jetson container (ros2-vision).
# Isolated: ROS_DOMAIN_ID=77 + localhost only, so the real vehicle never sees these topics.
#
#   docker cp analysis/scripts/fake_px4_mc.py ros2-vision:/tmp/
#   docker cp analysis/scripts/sim_mission4.sh ros2-vision:/tmp/
#   docker exec ros2-vision bash /tmp/sim_mission4.sh [seconds] [fake px4 args...]
#   e.g. docker exec ros2-vision bash /tmp/sim_mission4.sh 110 -p forward_cap_mps:=5.0
#
# Rebuild drone_control first if you changed it (see 00_START_HERE.md).
# A test bag is written to /workspace/ros2/flight_bags/ - delete it afterwards.
set -u
secs=${1:-100}; shift || true
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /workspace/ros2/ws/install_v117/setup.bash
O=/tmp/m4sim; rm -rf $O; mkdir -p $O
python3 /tmp/fake_px4_mc.py --ros-args "$@" > $O/px4.log 2>&1 &
ros2 launch drone_control mission_system.launch.py > $O/launch.log 2>&1 &
sleep 8
ros2 topic pub --once /mission/start std_msgs/msg/String "{data: '4'}" > /dev/null
for i in $(seq 5 5 "$secs"); do
  sleep 5
  echo "t+${i}s $(timeout 2 ros2 topic echo --once /mission4/status --field data 2>/dev/null | head -1)"
done
# background jobs of a non-interactive bash ignore SIGINT, so follow with SIGTERM (rosbag finalises on both)
pkill -INT -f "ros2 launch drone_control"; sleep 3
pkill -TERM -f "ros2 bag record|ros2 launch|drone_control|hardware_mission_router|fake_px4_mc.py"; sleep 3
echo "=== mission log"
grep -E "mission4_mc_pusher.*(phase|held|braking|ABORT)|Traceback|ERROR" $O/launch.log | head -40
echo "=== report (newest bag)"
ros2 run drone_control flight_report | head -30
