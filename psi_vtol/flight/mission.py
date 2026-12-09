"""Execute one plan using measured local NED coordinates and PX4 time."""
from dataclasses import dataclass
import math

import numpy as np

from .plan import takeoff_threshold
from .route import WaypointTrack


@dataclass
class Sample:
    time: float
    position: np.ndarray
    armed: bool
    offboard: bool
    landing: bool
    fw: bool
    transitioning: bool
    failsafe: bool = False


@dataclass
class Output:
    position: np.ndarray | None = None
    velocity: np.ndarray | None = None
    yaw: float = math.nan
    command: str | None = None


class Flight:
    def __init__(self, plan):
        self.plan = plan
        self.stage = plan.name
        self.step_index = -1
        self.action, self.phase = "wait", "WAIT"
        self.origin = None
        self.anchor = np.zeros(2)
        self.height = plan.steps[0].value
        self.heading = plan.heading
        self.track = None
        self.direction = None
        self.since = 0.0
        self.land_confirmed = False
        self.transition_started = False
        self.failure = ""

    def advance(self, now):
        self.step_index += 1
        step = self.plan.steps[self.step_index]
        self.action, self.phase, self.since = step.action, step.label, now
        self.transition_started = False
        self.track = None
        if self.action == "goto":
            self.anchor = step.value[:2].copy()
            if len(step.value) == 3:
                self.height = step.value[2]
        elif self.action == "track":
            self.track = WaypointTrack(self.anchor, step.value)
        elif self.action == "transition_fw":
            self.heading = step.value
            self.direction = np.array([math.cos(self.heading), math.sin(self.heading)])

    def fail(self, reason, now):
        self.failure = reason
        self.action, self.phase, self.since = "failed", "FAILED", now
        return Output()

    def tick(self, t):
        now = t.time
        if self.action in ("done", "failed"):
            return Output()
        if self.action == "wait":
            if t.armed:
                return self.fail("already armed at startup", now)
            self.origin = t.position.copy()
            self.action, self.phase, self.since = "connect", "CONNECT", now
        if t.failsafe:
            return self.fail("PX4 failsafe", now)
        if self.action == "land" and not t.armed:
            if not self.land_confirmed:
                return self.fail("disarmed before PX4 accepted landing", now)
            self.action, self.phase = "done", "DONE"
            return Output()
        if self.action not in ("connect", "land") and (not t.armed or not t.offboard):
            return self.fail("PX4 left armed Offboard flight", now)
        if self.action == "land" and t.landing:
            self.land_confirmed = True
            return Output()
        if self.action == "land" and not t.offboard:
            return self.fail("unexpected PX4 mode during landing", now)
        if self.action not in ("transition_fw", "cruise", "transition_mc") and (t.fw or t.transitioning):
            return self.fail("unexpected VTOL mode during multicopter flight", now)

        relative = t.position[:2] - self.origin[:2]
        level = self.origin[2] - self.height
        out = Output(position=np.array([*(self.origin[:2] + self.anchor), level]), yaw=self.heading)
        value = self.plan.steps[self.step_index].value if self.step_index >= 0 else None
        if self.action == "connect":
            out.position = self.origin.copy()
            if t.offboard and t.armed:
                self.origin = t.position.copy()
                self.advance(now)
            elif now - self.since >= 1.5:
                out.command = "arm" if t.offboard else "offboard"
        elif self.action == "takeoff":
            if self.origin[2] - t.position[2] >= takeoff_threshold(self.height):
                self.advance(now)
        elif self.action == "goto":
            reached_xy = np.linalg.norm(relative - self.anchor) <= self.plan.arrival_radius
            if reached_xy and (len(value) == 2 or abs(t.position[2] - level) <= 0.5):
                self.advance(now)
        elif self.action == "hold":
            if now - self.since >= value:
                self.advance(now)
        elif self.action == "track":
            velocity = self.track.velocity(relative, now - self.since)
            if self.track.on_final_leg and np.linalg.norm(relative - self.track.end) <= self.plan.arrival_radius:
                self.anchor = self.track.end.copy()
                out.position[:2] = self.origin[:2] + self.anchor
                self.advance(now)
            else:
                out.position[:2] = np.nan
                out.velocity = np.array([*velocity, math.nan])
                if np.any(velocity):
                    out.yaw = math.atan2(velocity[1], velocity[0])
        elif self.action in ("transition_fw", "cruise", "transition_mc"):
            station = (relative - self.anchor) @ self.direction
            out.position[:2] += (station + 5.0) * self.direction
            front = self.action == "transition_fw"
            if self.action == "cruise" or (front and t.transitioning):
                out.velocity = np.array([*(self.plan.px4["FW_AIRSPD_TRIM"] * self.direction), 0.0])
            if self.action == "cruise":
                if not t.fw or t.transitioning:
                    return self.fail("lost fixed-wing mode during cruise", now)
                out.yaw = math.nan
                if now - self.since >= value:
                    self.anchor = relative.copy()
                    self.advance(now)
            elif t.transitioning:
                self.transition_started = True
            elif t.fw == front:
                if not front:
                    self.anchor = relative.copy()
                self.advance(now)
            elif self.transition_started:
                return self.fail(f"PX4 cancelled {self.phase} transition", now)
            else:
                out.command = "fw" if front else "mc"
        elif self.action == "land":
            out.command = "land"
        return out
