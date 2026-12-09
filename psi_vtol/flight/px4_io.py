"""Send a flight plan to PX4 v1.15 over ROS 2."""
import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from .mission import Flight, Sample
from .plan import Plan


class FlightNode(Node):
    def __init__(self, mission):
        super().__init__("vtol_flight")
        self.mission = mission
        self.local = self.status = None
        self.received = {}
        self.last_command = (None, -math.inf)
        self.started = time.monotonic()
        qos = qos_profile_sensor_data
        self.create_subscription(VehicleLocalPosition, "fmu/out/vehicle_local_position",
                                 lambda msg: self.receive("local", msg), qos)
        self.create_subscription(VehicleStatus, "fmu/out/vehicle_status",
                                 lambda msg: self.receive("status", msg), qos)
        self.create_subscription(VehicleCommandAck, "fmu/out/vehicle_command_ack", self.ack, qos)
        self.heartbeat = self.create_publisher(OffboardControlMode, "fmu/in/offboard_control_mode", 1)
        self.target = self.create_publisher(TrajectorySetpoint, "fmu/in/trajectory_setpoint", 1)
        self.command = self.create_publisher(VehicleCommand, "fmu/in/vehicle_command", 1)
        self.create_timer(0.05, self.step)

    def receive(self, name, msg):
        setattr(self, name, msg)
        self.received[name] = time.monotonic()

    def ack(self, msg):
        if msg.target_component == 191 and msg.result not in (0, 5):
            self.get_logger().warning(f"{self.mission.phase}: PX4 command {msg.command} returned {msg.result}")

    def event(self, stamp):
        m = self.mission
        print(json.dumps(dict(stage=m.stage, phase=m.phase, action=m.action, step=m.step_index, t=stamp, reason=m.failure,
                              origin=None if m.origin is None else m.origin.tolist())), flush=True)

    def step(self):
        p, status = self.local, self.status
        m = self.mission
        wall = time.monotonic()
        stamp = p.timestamp * 1e-6 if p else 0.0
        ready = (p is not None and status is not None and wall - min(self.received.values()) < 2.0
                 and p.xy_valid and p.z_valid and all(math.isfinite(v) for v in (p.x, p.y, p.z)))
        if not ready:
            if m.action != "wait" or wall - self.started > 30:
                m.fail("missing, stale or invalid PX4 state", stamp)
                self.event(stamp)
            return
        phase = (m.phase, m.step_index)
        sample = Sample(stamp, np.array([p.x, p.y, p.z]),
                        status.arming_state == status.ARMING_STATE_ARMED,
                        status.nav_state == status.NAVIGATION_STATE_OFFBOARD,
                        status.nav_state == status.NAVIGATION_STATE_AUTO_LAND,
                        status.vehicle_type == status.VEHICLE_TYPE_FIXED_WING,
                        status.in_transition_mode, status.failsafe)
        track = m.track
        passed = track.passed if track else 0
        out = m.tick(sample)
        if track and passed != track.passed:
            print(json.dumps(dict(event="waypoint", step=phase[1], first=passed + 1, last=track.passed, t=stamp)), flush=True)
        if phase != (m.phase, m.step_index):
            self.event(stamp)
        if out.position is not None:
            heartbeat = OffboardControlMode(timestamp=p.timestamp, position=True)
            nan3 = [math.nan] * 3
            msg = TrajectorySetpoint(timestamp=p.timestamp, position=out.position.tolist(),
                                     velocity=nan3 if out.velocity is None else out.velocity.tolist(),
                                     acceleration=nan3,
                                     jerk=nan3, yaw=out.yaw, yawspeed=math.nan)
            self.heartbeat.publish(heartbeat)
            self.target.publish(msg)
        if out.command is not None:
            last, sent = self.last_command
            if last != out.command or stamp - sent >= 1.0:
                self.send(out.command, p.timestamp)
                self.last_command = (out.command, stamp)

    def send(self, name, timestamp):
        msg = VehicleCommand(timestamp=timestamp, target_system=self.status.system_id,
                             target_component=self.status.component_id, source_system=255,
                             source_component=191, from_external=True)
        if name == "offboard":
            msg.command, msg.param1, msg.param2 = msg.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
        elif name == "arm":
            msg.command, msg.param1 = msg.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0
        elif name in ("fw", "mc"):
            msg.command = msg.VEHICLE_CMD_DO_VTOL_TRANSITION
            msg.param1 = 4.0 if name == "fw" else 3.0
        elif name == "land":
            msg.command = msg.VEHICLE_CMD_NAV_LAND
            msg.param4 = msg.param5 = msg.param6 = msg.param7 = math.nan
        self.command.publish(msg)


def run(mission):
    rclpy.init()
    node = FlightNode(mission)
    try:
        while rclpy.ok() and node.mission.action not in ("done", "failed"):
            rclpy.spin_once(node, timeout_sec=0.25)
        return 0 if node.mission.action == "done" else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    return run(Flight(Plan.load(args.plan)))


if __name__ == "__main__":
    sys.exit(main())
