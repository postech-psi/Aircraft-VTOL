#!/bin/bash
# Mission 5 (U-turn) dry run on the Jetson host: PX4 DTC SITL (SIH standard VTOL, no Gazebo)
# + a separate XRCE agent + the real mission 5 launch, all on DDS domain 77 / UDP 8898.
# Isolation is by DDS domain (77 vs flight 0). ROS_LOCALHOST_ONLY=1 breaks discovery with
# the XRCE agent (it ignores that setting), so it is 0 here.
# The flight agent (container microxrce-agent) uses serial and domain 0, so nothing here
# reaches the vehicle.
#
#   bash sim_mission5_sih.sh [seconds]       (run as psi on the Jetson host)
#
# SIH flies PX4's generic standard VTOL (its own mass, pusher, wing), not our airframe.
# It checks the mission/safety/firmware logic and the flight path, not our performance.
set -u
SECS=${1:-240}
PX4=~/PX4-Autopilot-1.17-dtc/build/px4_sitl_default
W=/tmp/m5sim; rm -rf $W; mkdir -p $W/rootfs
STAMP=$(date +%Y%m%d_%H%M%S)

cleanup() {
  # Only processes whose environment says ROS_DOMAIN_ID=77 (never the flight stack).
  docker exec ros2-vision bash -c 'for sig in INT TERM; do \
    for p in $(pgrep -f "ros2|drone_control"); do \
      tr "\0" "\n" < /proc/$p/environ 2>/dev/null | grep -qx ROS_DOMAIN_ID=77 && kill -$sig $p; done; sleep 5; done' 2>/dev/null
  pkill -INT -f "bin/px4 -d -w $W/rootfs" 2>/dev/null; sleep 2; pkill -KILL -f "bin/px4 -d -w $W/rootfs" 2>/dev/null
  docker rm -f m5sim-agent >/dev/null 2>&1
}
trap cleanup EXIT

# 1. XRCE agent for the SITL only (UDP 8898, domain chosen by the client: 77).
docker run -d --rm --name m5sim-agent --network host -e ROS_DOMAIN_ID=77 -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  jetson-microxrce-agent:latest bash -lc 'MicroXRCEAgent udp4 -p 8898' >/dev/null

# 2. PX4 SITL, SIH standard VTOL, with the flight vehicle's DTC/transition/airspeed values.
export PX4_SYS_AUTOSTART=10043 PX4_SIM_MODEL=sihsim_standard_vtol HEADLESS=1
# rcS sets UXRCE_DDS_DOM_ID from ROS_DOMAIN_ID and the port from PX4_UXRCE_DDS_PORT
# (PX4_PARAM_UXRCE_* would be overwritten).
export ROS_DOMAIN_ID=77 PX4_UXRCE_DDS_PORT=8898
export PX4_PARAM_VT_DTC_EN=1 PX4_PARAM_VT_DTC_SF_EN=1 PX4_PARAM_VT_DTC_ESC_REQ=0
export PX4_PARAM_VT_DTC_SLEW=0.45 PX4_PARAM_VT_DTC_JERK=0.9 PX4_PARAM_VT_DTC_CMIN=0.15
export PX4_PARAM_VT_DTC_FREEZE=0.5 PX4_PARAM_VT_DTC_G_LIM=0.3 PX4_PARAM_VT_DTC_G_ABT=0.4
export PX4_PARAM_VT_ARSP_TRANS=7 PX4_PARAM_VT_ARSP_BLEND=6 PX4_PARAM_VT_TRANS_TIMEOUT=15
export PX4_PARAM_VT_F_TRANS_DUR=5 PX4_PARAM_VT_TRANS_MIN_TM=2 PX4_PARAM_VT_B_DEC_MSS=2
export PX4_PARAM_FW_AIRSPD_MIN=10 PX4_PARAM_FW_AIRSPD_STALL=7 PX4_PARAM_FW_AIRSPD_TRIM=15
export PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_DISARM_PRFLT=60
# SIH heading variance sits at ~10 deg, above the mission's 5 deg start gate (real vehicle passes).
export PX4_PARAM_EKF2_HEAD_NOISE=0.05
# Same as proposed for the vehicle: filter vibration out of the DTC g signal.
export PX4_PARAM_IMU_ACCEL_CUTOFF=${IMU_ACCEL_CUTOFF:-5}
(cd $PX4 && ./bin/px4 -d -w $W/rootfs $PX4/etc > $W/px4.log 2>&1) &
sleep 25
grep -q -i "ready for takeoff\|Startup script returned successfully" $W/px4.log || { echo "PX4 SITL did not start:"; tail -20 $W/px4.log; exit 1; }
# Hard guard: never let the sim talk on the flight domain/port.
grep -q "UXRCE_DDS_DOM_ID: curr: [0-9]* -> new: 77" $W/px4.log && grep -q "port:8898" $W/px4.log \
  && ! grep -q "UXRCE_DDS_DOM_ID: curr: 77 -> new: 0" $W/px4.log \
  || { echo "SITL DDS not on domain 77 / port 8898, stopping:"; grep -i uxrce $W/px4.log; exit 1; }
echo "SITL DDS: domain 77, UDP 8898"

# 3. Mission 5 launch (same profile/model as the field), isolated ROS domain.
docker exec -d ros2-vision bash -c "export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=0; \
  source /opt/ros/humble/setup.bash; source /workspace/ros2/ws/install_v117/setup.bash; \
  ros2 launch drone_control transition_hardware_profile.launch.py mission:=5 > /tmp/m5sim_launch.log 2>&1"
sleep 20

# 4. START (what the router sends after READY), then wait.
docker exec ros2-vision bash -c "export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=0; \
  source /opt/ros/humble/setup.bash; \
  for i in 1 2 3 4 5 6; do \
    r=\$(timeout 3 ros2 topic echo --once /safety/ready --field data 2>/dev/null | head -1); \
    s=\$(timeout 3 ros2 topic echo --once /mission_test_tr/status --field data 2>/dev/null | head -1); \
    echo \"ready=\$r status=\$s\"; [ \"\$r\" = READY ] && [ \"\$s\" = WAIT_START ] && break; sleep 3; done; \
  ros2 topic pub -r 2 -t 4 /mission/integrated_start std_msgs/msg/String '{data: START}' > /dev/null; echo START sent"
# (--once can publish before discovery matches the mission node, and the START is lost.)
for t in $(seq 10 10 "$SECS"); do
  sleep 10
  s=$(docker exec ros2-vision bash -c "export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=0; source /opt/ros/humble/setup.bash; \
      timeout 3 ros2 topic echo --once /mission_test_tr/status --field data 2>/dev/null | head -1")
  echo "t+${t}s $s"
  case "$s" in MISSION_DONE*|FAILED*) break;; esac
done
sleep 3
echo "=== mission/safety log"
docker exec ros2-vision bash -c "grep -E 'mission_test_tr\]|\[safety\]|ERROR|Traceback' /tmp/m5sim_launch.log | grep -v 'Mux source' | head -80"
echo "=== px4 log (transition/failsafe)"
grep -i -E "transition|failsafe|abort|quadchute|DTC|takeoff|landing|disarm" $W/px4.log | head -40
# Keep the bag, renamed so it is never mistaken for a flight.
docker exec ros2-vision bash -c "cd /workspace/ros2/flight_bags && b=\$(ls -td m5_* 2>/dev/null | head -1); \
  [ -n \"\$b\" ] && mv \$b /workspace/ros2/flight_bags/SIM_\$b && echo bag=/workspace/ros2/flight_bags/SIM_\$b"
