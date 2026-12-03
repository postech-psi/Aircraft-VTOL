#!/usr/bin/env python3
"""Minimal fake PX4 (multicopter only) for offline tests of the Jetson mission stack.

Point-mass vehicle. Follows /fmu/in/trajectory_setpoint in Offboard, handles
DO_SET_MODE(offboard), ARM and NAV_LAND, and publishes the /fmu/out topics the
mission, mux and safety nodes read. Run with a private ROS_DOMAIN_ID.

  --ros-args -p forward_cap_mps:=0.3   simulate "pusher not helping / pitch clamped"
  --ros-args -p kill_offboard_at:=40   drop Offboard after 40 s (pilot takeover)
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import (DebugArray, OffboardControlMode, SensorCombined, TrajectorySetpoint, VehicleAttitude,
                          VehicleCommand, VehicleCommandAck, VehicleLandDetected,
                          VehicleLocalPosition, VehicleStatus)

G = 9.80665


class FakePx4(Node):
    def __init__(self):
        super().__init__('fake_px4')
        self.declare_parameter('forward_cap_mps', -1.0)
        self.declare_parameter('kill_offboard_at', -1.0)
        self.declare_parameter('heading_deg', 30.0)
        self.cap = float(self.get_parameter('forward_cap_mps').value)
        self.kill_at = float(self.get_parameter('kill_offboard_at').value)
        self.yaw = math.radians(float(self.get_parameter('heading_deg').value))
        self.p = np.array([3.0, -2.0, -0.05])
        self.v = np.zeros(3)
        self.a = np.zeros(3)
        self.armed = False
        self.nav = VehicleStatus.NAVIGATION_STATE_POSCTL
        self.landed = True
        self.landed_since = None
        self.sp = None
        self.offboard_hb = -math.inf
        self.t0 = self.now()
        sub = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        pub = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.on_sp, sub)
        self.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode',
                                 lambda m: setattr(self, 'offboard_hb', self.now()), sub)
        self.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', self.on_cmd, sub)
        self.pubs = {name: self.create_publisher(cls, '/fmu/out/' + name, pub) for name, cls in (
            ('vehicle_local_position', VehicleLocalPosition), ('vehicle_status', VehicleStatus),
            ('vehicle_attitude', VehicleAttitude), ('vehicle_land_detected', VehicleLandDetected),
            ('sensor_combined', SensorCombined), ('vehicle_command_ack', VehicleCommandAck),
            ('debug_array', DebugArray))}
        self.tick = 0
        # PX4 1.17 publishes these two with a _v1 suffix; publish both names.
        self.v1 = {name: self.create_publisher(cls, '/fmu/out/' + name + '_v1', pub) for name, cls in (
            ('vehicle_local_position', VehicleLocalPosition), ('vehicle_status', VehicleStatus))}
        self.last = self.now()
        self.create_timer(0.02, self.step)
        self.create_timer(0.5, self.publish_slow)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def us(self):
        return self.get_clock().now().nanoseconds // 1000

    def on_sp(self, msg):
        self.sp = msg

    def ack(self, command, result):
        self.pubs['vehicle_command_ack'].publish(VehicleCommandAck(timestamp=self.us(), command=command,
                                                                   result=result))

    def on_cmd(self, msg):
        c = msg.command
        if c == VehicleCommand.VEHICLE_CMD_DO_SET_MODE and int(msg.param2) == 6:
            ok = self.now() - self.offboard_hb < 0.5
            if ok:
                self.nav = VehicleStatus.NAVIGATION_STATE_OFFBOARD
            self.ack(c, 0 if ok else 4)
        elif c == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            self.armed = msg.param1 > 0.5
            self.ack(c, 0)
        elif c == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            self.nav = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            self.ack(c, 0)
        else:
            self.ack(c, 0)

    def step(self):
        now = self.now()
        dt, self.last = min(now - self.last, 0.05), now
        t = now - self.t0
        if self.nav == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            if self.kill_at > 0 and t > self.kill_at:
                self.get_logger().warn('simulated pilot takeover -> POSCTL')
                self.nav = VehicleStatus.NAVIGATION_STATE_POSCTL
                self.kill_at = -1
            elif now - self.offboard_hb > 0.5:
                self.get_logger().warn('offboard heartbeat lost -> AUTO_LOITER')
                self.nav = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
        v_cmd = np.zeros(3)
        if self.armed and self.nav == VehicleStatus.NAVIGATION_STATE_OFFBOARD and self.sp is not None:
            pos = np.array(self.sp.position, dtype=float)
            vel = np.array(self.sp.velocity, dtype=float)
            ff = np.where(np.isfinite(vel), vel, 0.0)
            v_cmd = ff + np.where(np.isfinite(pos), 1.0 * (pos - self.p), 0.0)
        elif self.armed and self.nav == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            v_cmd = np.array([0.0, 0.0, 0.7])
        v_cmd[:2] *= min(1.0, 8.0 / max(np.linalg.norm(v_cmd[:2]), 1e-9))  # MPC_XY_VEL_MAX
        v_cmd[2] = float(np.clip(v_cmd[2], -1.5, 1.0))
        if self.cap >= 0:
            fwd = np.array([math.cos(self.yaw), math.sin(self.yaw)])
            along = v_cmd[:2] @ fwd
            if along > self.cap:
                v_cmd[:2] -= (along - self.cap) * fwd
        if not self.armed or (self.landed and v_cmd[2] >= 0):
            v_cmd[:] = 0.0
        a = np.clip((v_cmd - self.v) / 0.5, -3.0, 3.0)
        self.a = a
        self.v += a * dt
        self.p += self.v * dt
        if self.p[2] >= -0.05:
            self.p[2] = -0.05
            self.v[2] = min(self.v[2], 0.0)
            self.landed = not self.armed or v_cmd[2] >= 0
        else:
            self.landed = False
        if self.landed and self.armed and self.nav == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            self.landed_since = self.landed_since or now
            if now - self.landed_since > 1.0:
                self.armed = False
                self.nav = VehicleStatus.NAVIGATION_STATE_POSCTL
                self.landed_since = None
        # attitude from horizontal acceleration (MC tilts into acceleration)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ax_b = c * a[0] + s * a[1]
        ay_b = -s * a[0] + c * a[1]
        pitch = -math.atan2(ax_b, G)
        roll = math.atan2(ay_b, G)
        cy, sy = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        q = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
             cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
        ts = self.us()
        self.pubs['vehicle_attitude'].publish(VehicleAttitude(timestamp=ts, timestamp_sample=ts, q=q))
        # specific force in FRD body = R^T (a - g_ned); hover reads [0, 0, -g]
        w, x, y, z = q
        r = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                      [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                      [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
        f = r.T @ (a - np.array([0.0, 0.0, G]))
        self.pubs['sensor_combined'].publish(SensorCombined(
            timestamp=ts, gyro_rad=[0.0, 0.0, 0.0], accelerometer_m_s2=[float(v) for v in f],
            accelerometer_timestamp_relative=0, accelerometer_clipping=0))
        self.publish_both('vehicle_local_position', VehicleLocalPosition(
            timestamp=ts, timestamp_sample=ts, xy_valid=True, z_valid=True, v_xy_valid=True,
            v_z_valid=True, x=float(self.p[0]), y=float(self.p[1]), z=float(self.p[2]),
            vx=float(self.v[0]), vy=float(self.v[1]), vz=float(self.v[2]),
            heading=float(self.yaw), heading_good_for_control=True, ref_timestamp=1))
        self.tick += 1
        if self.tick % 5 == 0:  # DTC status (id 38101) at 10 Hz: pusher, lift, pitch setpoint
            data = [0.0] * 58
            data[4] = float(np.clip((v_cmd[:2] @ np.array([c, s])) / 5.0, 0.0, 1.0)) if self.armed else 0.0
            data[5] = 0.5 if self.armed else 0.0
            data[18] = float(pitch)
            self.pubs['debug_array'].publish(DebugArray(timestamp=ts, id=38101, name=list(b'VT_DTC_OU\x00'), data=data))

    def publish_both(self, name, msg):
        self.pubs[name].publish(msg)
        self.v1[name].publish(msg)

    def publish_slow(self):
        ts = self.us()
        self.publish_both('vehicle_status', VehicleStatus(
            timestamp=ts, arming_state=(VehicleStatus.ARMING_STATE_ARMED if self.armed
                                        else VehicleStatus.ARMING_STATE_DISARMED),
            nav_state=self.nav, vehicle_type=VehicleStatus.VEHICLE_TYPE_ROTARY_WING, is_vtol=True,
            in_transition_mode=False, failsafe=False))
        self.pubs['vehicle_land_detected'].publish(VehicleLandDetected(timestamp=ts, landed=bool(self.landed)))


def main():
    rclpy.init()
    node = FakePx4()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
