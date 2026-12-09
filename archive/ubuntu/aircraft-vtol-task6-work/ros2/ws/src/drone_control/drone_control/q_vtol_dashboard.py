#!/usr/bin/env python3
import sys
import os
import math
import time
from collections import deque

import numpy as np

from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
import pyqtgraph.opengl as gl

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from rcl_interfaces.msg import Log
from std_msgs.msg import String

from px4_msgs.msg import (
    VehicleLocalPosition,
    VehicleAttitude,
    VehicleAcceleration,
    VehicleStatus,
    AirspeedValidated,
    BatteryStatus,
)

from ament_index_python.packages import get_package_share_directory

G = 9.80665

CONFIG = {
    "topics": {
        "local_position": "/fmu/out/vehicle_local_position",
        "attitude": "/fmu/out/vehicle_attitude",
        "acceleration": "/fmu/out/vehicle_acceleration",
        "vehicle_status": "/fmu/out/vehicle_status",
        "airspeed": "/fmu/out/airspeed_validated",
        "battery": "/fmu/out/battery_status",

        # q_supervision이 publish하는 토픽
        "mission_status": "/mission/status",
    },

    "path": {
        # [North, East, Down]
        "waypoints_ned": [
            [0.0,  0.0, -5.0],
            [0.0, 30.0, -5.0],
            [10.0, 30.0, -5.0],
            [10.0, 0.0, -5.0],
            [0.0,  0.0, -5.0],
        ],
    },

    "airframe": {
        "air_density_kg_m3": 1.225,
        "wing_area_m2": 0.70,

        # 일단 GUI 표시용 추정값
        "cl_est": 0.60,
        "cd_est": 0.08,

        "transition_start_airspeed_mps": 5.0,
        "transition_complete_airspeed_mps": 15.0,
    },

    "logs": {
        "subscribe_rosout": True,
        "tail_file": "/tmp/vtol_launch.log",
    },

    "display": {
        "ui_hz": 10,
        "trace_points": 5000,
        "max_log_lines": 2000,
    },
}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def safe_float(v, default=float("nan")):
    try:
        f = float(v)
        return f if math.isfinite(f) else default
    except Exception:
        return default


def q_to_rpy_wxyz(q):
    """PX4 VehicleAttitude.q = [w, x, y, z]. Returns roll,pitch,yaw [rad]."""
    w, x, y, z = [float(v) for v in q]

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def quat_to_rotmat_wxyz(q):
    w, x, y, z = [float(v) for v in q]
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if n < 1e-9:
        return np.eye(3)
    w, x, y, z = w/n, x/n, y/n, z/n

    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=float)


def path_progress_fraction(north, east, waypoints):
    """
    Project current position onto nearest segment of planned path.
    Returns 0..1 progress along total path.
    """
    if len(waypoints) < 2:
        return 0.0

    p = np.array([north, east], dtype=float)
    pts = [np.array([wp[0], wp[1]], dtype=float) for wp in waypoints]

    seg_lens = [float(np.linalg.norm(pts[i+1] - pts[i])) for i in range(len(pts)-1)]
    total = sum(seg_lens)
    if total < 1e-6:
        return 0.0

    best_dist = float("inf")
    best_s = 0.0
    s0 = 0.0

    for i, L in enumerate(seg_lens):
        if L < 1e-9:
            continue
        a, b = pts[i], pts[i+1]
        ab = b - a
        t = clamp(float(np.dot(p-a, ab) / np.dot(ab, ab)), 0.0, 1.0)
        proj = a + t * ab
        d = float(np.linalg.norm(p - proj))
        if d < best_dist:
            best_dist = d
            best_s = s0 + t * L
        s0 += L

    return clamp(best_s / total, 0.0, 1.0)


class FlightData:
    def __init__(self):
        self.n = 0.0
        self.e = 0.0
        self.d = 0.0
        self.vn = 0.0
        self.ve = 0.0
        self.vd = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.q = [1.0, 0.0, 0.0, 0.0]

        self.g_force = 1.0
        self.airspeed = float("nan")
        self.lift = float("nan")
        self.drag = float("nan")

        self.transition_active = False
        self.transition_to_fw = False
        self.transition_pct = 0.0
        self.vehicle_type = 0
        self.armed = False
        self.failsafe = False
        self.nav_state = 0

        self.batt_v = float("nan")
        self.batt_a = float("nan")
        self.batt_remaining = float("nan")

        self.mission_state = "UNKNOWN"
        self.first_armed_monotonic = None


class DashboardRosNode(Node):
    def __init__(self, cfg, data, log_callback):
        super().__init__("q_vtol_dashboard")
        self.cfg = cfg
        self.data = data
        self.log_callback = log_callback

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        qos_reliable = QoSProfile(depth=10)

        t = cfg["topics"]

        self.create_subscription(
            VehicleLocalPosition, t["local_position"], self.cb_local_position, qos_sensor)
        self.create_subscription(
            VehicleAttitude, t["attitude"], self.cb_attitude, qos_sensor)
        self.create_subscription(
            VehicleAcceleration, t["acceleration"], self.cb_accel, qos_sensor)
        self.create_subscription(
            VehicleStatus, t["vehicle_status"], self.cb_status, qos_sensor)
        self.create_subscription(
            AirspeedValidated, t["airspeed"], self.cb_airspeed, qos_sensor)
        self.create_subscription(
            BatteryStatus, t["battery"], self.cb_battery, qos_sensor)

        mission_topic = t.get("mission_status", "")
        if mission_topic:
            self.create_subscription(String, mission_topic, self.cb_mission_state, qos_reliable)

        if cfg.get("logs", {}).get("subscribe_rosout", True):
            self.create_subscription(Log, "/rosout", self.cb_rosout, 100)

    def cb_local_position(self, msg):
        self.data.n = safe_float(msg.x, self.data.n)
        self.data.e = safe_float(msg.y, self.data.e)
        self.data.d = safe_float(msg.z, self.data.d)
        self.data.vn = safe_float(msg.vx, self.data.vn)
        self.data.ve = safe_float(msg.vy, self.data.ve)
        self.data.vd = safe_float(msg.vz, self.data.vd)

    def cb_attitude(self, msg):
        q = list(msg.q)
        if len(q) == 4 and all(math.isfinite(float(v)) for v in q):
            self.data.q = q
            self.data.roll, self.data.pitch, self.data.yaw = q_to_rpy_wxyz(q)

    def cb_accel(self, msg):
        xyz = list(msg.xyz)
        if len(xyz) == 3:
            a = math.sqrt(sum(float(v) ** 2 for v in xyz))
            self.data.g_force = a / G

    def cb_status(self, msg):
        self.data.vehicle_type = int(msg.vehicle_type)
        self.data.transition_active = bool(msg.in_transition_mode)
        self.data.transition_to_fw = bool(msg.in_transition_to_fw)
        self.data.failsafe = bool(msg.failsafe)
        self.data.nav_state = int(msg.nav_state)

        armed_state = getattr(msg, "arming_state", 0)
        armed_const = getattr(msg, "ARMING_STATE_ARMED", 2)
        self.data.armed = (armed_state == armed_const)

        if self.data.armed and self.data.first_armed_monotonic is None:
            self.data.first_armed_monotonic = time.monotonic()
        elif not self.data.armed:
            # If you prefer cumulative armed time across re-arm, remove this reset.
            self.data.first_armed_monotonic = None

        # Transition percentage:
        # PX4 gives transition flags, but not a generic 0..100% scalar.
        # This estimate uses airspeed thresholds from config.
        acfg = self.cfg["airframe"]
        v0 = float(acfg["transition_start_airspeed_mps"])
        v1 = float(acfg["transition_complete_airspeed_mps"])

        if self.data.transition_active:
            v = self.data.airspeed
            if math.isfinite(v) and v1 > v0:
                pct = (v - v0) / (v1 - v0)
                self.data.transition_pct = 100.0 * clamp(pct, 0.0, 1.0)
            else:
                self.data.transition_pct = 0.0
        else:
            # fixed-wing -> complete; rotary-wing -> 0
            fw_const = getattr(msg, "VEHICLE_TYPE_FIXED_WING", 2)
            self.data.transition_pct = 100.0 if msg.vehicle_type == fw_const else 0.0

    def cb_airspeed(self, msg):
        v = safe_float(msg.true_airspeed_m_s)
        if not math.isfinite(v):
            v = safe_float(msg.calibrated_airspeed_m_s)
        self.data.airspeed = v

        # Approximate aero load estimates. Not direct measurements.
        acfg = self.cfg["airframe"]
        rho = float(acfg["air_density_kg_m3"])
        S = float(acfg["wing_area_m2"])
        cl = float(acfg["cl_est"])
        cd = float(acfg["cd_est"])
        if math.isfinite(v):
            qdyn = 0.5 * rho * v * v
            self.data.lift = qdyn * S * cl
            self.data.drag = qdyn * S * cd

    def cb_battery(self, msg):
        self.data.batt_v = safe_float(msg.voltage_v)
        self.data.batt_a = safe_float(msg.current_a)
        rem = safe_float(msg.remaining)
        self.data.batt_remaining = rem * 100.0 if math.isfinite(rem) and rem >= 0 else float("nan")

    def cb_mission_state(self, msg):
        self.data.mission_state = msg.data

    def cb_rosout(self, msg):
        # /rosout contains node logger output. Launch framework's own stdout lines
        # may not appear here; optional file-tail below covers that.
        level = int(msg.level)
        level_name = {
            10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"
        }.get(level, str(level))
        self.log_callback(f"[{level_name}] [{msg.name}] {msg.msg}")


class LogFileTail(QtCore.QObject):
    line = QtCore.pyqtSignal(str)

    def __init__(self, path):
        super().__init__()
        self.path = path
        self.fp = None
        self.inode = None

    def poll(self):
        if not self.path:
            return
        try:
            stat = os.stat(self.path)
            inode = (stat.st_dev, stat.st_ino)

            if self.fp is None or inode != self.inode:
                if self.fp:
                    self.fp.close()
                self.fp = open(self.path, "r", errors="replace")
                self.fp.seek(0, os.SEEK_END)
                self.inode = inode

            while True:
                line = self.fp.readline()
                if not line:
                    break
                self.line.emit(line.rstrip("\n"))
        except FileNotFoundError:
            pass
        except Exception as e:
            self.line.emit(f"[GUI] log tail error: {e}")


class MetricLabel(QtWidgets.QFrame):
    def __init__(self, title, unit=""):
        super().__init__()
        self.unit = unit
        self.setFrameShape(QtWidgets.QFrame.StyledPanel)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(8, 5, 8, 5)
        self.title = QtWidgets.QLabel(title)
        self.title.setStyleSheet("font-size: 11px; color: #A8B0BD;")
        self.value = QtWidgets.QLabel("--")
        self.value.setStyleSheet("font-size: 19px; font-weight: 700;")
        lay.addWidget(self.title)
        lay.addWidget(self.value)

    def set_value(self, value, fmt="{:.2f}"):
        if isinstance(value, str):
            self.value.setText(value)
            return
        if value is None or not math.isfinite(float(value)):
            self.value.setText("--")
            return
        self.value.setText(fmt.format(float(value)) + (f" {self.unit}" if self.unit else ""))


class Vtol3DView(gl.GLViewWidget):
    def __init__(self):
        super().__init__()
        self.setCameraPosition(distance=12, elevation=20, azimuth=45)

        grid = gl.GLGridItem()
        grid.scale(1, 1, 1)
        self.addItem(grid)

        # Body geometry in FRD-ish body coordinates:
        # x: forward, y: right, z: down. Display uses z-up, so z is flipped.
        self.body_segments = [
            np.array([[-2.0, 0.0, 0.0], [ 2.3, 0.0, 0.0]]),  # fuselage
            np.array([[ 0.0,-3.2, 0.0], [ 0.0, 3.2, 0.0]]),  # wing
            np.array([[-1.7,-1.2, 0.0], [-1.7, 1.2, 0.0]]),  # tail
            np.array([[ 1.8, 0.0, 0.0], [ 2.3, 0.0,-0.35]]), # nose marker
        ]
        self.lines = []
        for seg in self.body_segments:
            item = gl.GLLinePlotItem(pos=seg, width=4, antialias=True)
            self.addItem(item)
            self.lines.append(item)

        # Body axes
        self.axis_src = [
            np.array([[0,0,0],[2,0,0]], dtype=float),
            np.array([[0,0,0],[0,2,0]], dtype=float),
            np.array([[0,0,0],[0,0,-2]], dtype=float),
        ]
        self.axes = []
        for src in self.axis_src:
            item = gl.GLLinePlotItem(pos=src, width=2, antialias=True)
            self.addItem(item)
            self.axes.append(item)

    def update_attitude(self, q):
        R = quat_to_rotmat_wxyz(q)

        # Convert FRD z-down to display z-up after rotation.
        flip = np.diag([1.0, 1.0, -1.0])

        for src, item in zip(self.body_segments, self.lines):
            pts = (R @ src.T).T
            pts = (flip @ pts.T).T
            item.setData(pos=pts)

        for src, item in zip(self.axis_src, self.axes):
            pts = (R @ src.T).T
            pts = (flip @ pts.T).T
            item.setData(pos=pts)


class DashboardWindow(QtWidgets.QMainWindow):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.data = FlightData()
        self.trace_n = deque(maxlen=int(cfg["display"]["trace_points"]))
        self.trace_e = deque(maxlen=int(cfg["display"]["trace_points"]))

        self.setWindowTitle("VTOL Flight Dashboard")
        self.resize(1800, 1000)

        pg.setConfigOptions(antialias=True)

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        outer = QtWidgets.QHBoxLayout(root)
        outer.setContentsMargins(6, 6, 6, 6)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        outer.addWidget(splitter)

        # ---------------- Left ----------------
        left = QtWidgets.QWidget()
        left_lay = QtWidgets.QVBoxLayout(left)
        left_lay.setContentsMargins(2, 2, 2, 2)

        metrics = QtWidgets.QGridLayout()
        self.m = {}

        metric_defs = [
            ("N", "N position", "m"), ("E", "E position", "m"), ("ALT", "Altitude", "m"),
            ("VN", "V North", "m/s"), ("VE", "V East", "m/s"), ("VZ", "V Down", "m/s"),
            ("ROLL", "Roll", "deg"), ("PITCH", "Pitch", "deg"), ("YAW", "Yaw", "deg"),
            ("TIME", "Flight time", ""), ("STATE", "Mission state", ""), ("PROGRESS", "Path progress", "%"),
        ]
        for i, (key, title, unit) in enumerate(metric_defs):
            w = MetricLabel(title, unit)
            self.m[key] = w
            metrics.addWidget(w, i // 4, i % 4)
        left_lay.addLayout(metrics)

        # Path plot
        self.path_plot = pg.PlotWidget(title="Planned path / Real-time track")
        self.path_plot.setLabel("bottom", "East", units="m")
        self.path_plot.setLabel("left", "North", units="m")
        self.path_plot.showGrid(x=True, y=True)
        self.path_plot.setAspectLocked(True, ratio=1)

        waypoints = cfg["path"]["waypoints_ned"]
        pn = [p[0] for p in waypoints]
        pe = [p[1] for p in waypoints]
        self.planned_curve = self.path_plot.plot(pe, pn, pen=pg.mkPen(width=2), symbol="o", name="planned")
        self.actual_curve = self.path_plot.plot([], [], pen=pg.mkPen(width=2), name="actual")
        self.current_dot = self.path_plot.plot([], [], pen=None, symbol="o", symbolSize=10)
        left_lay.addWidget(self.path_plot, 4)

        # Transition panel
        trans_box = QtWidgets.QGroupBox("VTOL transition")
        trans_grid = QtWidgets.QGridLayout(trans_box)

        self.t = {}
        trans_defs = [
            ("AIRSPEED", "Airspeed", "m/s"),
            ("LIFT", "Lift (est.)", "N"),
            ("DRAG", "Drag (est.)", "N"),
            ("G", "G-force", "g"),
            ("MODE", "VTOL state", ""),
            ("ARMED", "Armed / Failsafe", ""),
        ]
        for i, (key, title, unit) in enumerate(trans_defs):
            w = MetricLabel(title, unit)
            self.t[key] = w
            trans_grid.addWidget(w, i // 3, i % 3)

        self.transition_bar = QtWidgets.QProgressBar()
        self.transition_bar.setRange(0, 1000)
        self.transition_bar.setFormat("Transition %p%")
        trans_grid.addWidget(self.transition_bar, 2, 0, 1, 3)
        left_lay.addWidget(trans_box)

        # Battery
        batt_box = QtWidgets.QGroupBox("Battery")
        batt_grid = QtWidgets.QGridLayout(batt_box)
        self.b = {}
        for i, (key, title, unit) in enumerate([
            ("V", "Voltage", "V"), ("A", "Current", "A"), ("REM", "Remaining", "%")
        ]):
            w = MetricLabel(title, unit)
            self.b[key] = w
            batt_grid.addWidget(w, 0, i)
        left_lay.addWidget(batt_box)

        # Terminal
        log_box = QtWidgets.QGroupBox("Launch / ROS log")
        log_lay = QtWidgets.QVBoxLayout(log_box)
        self.log_text = QtWidgets.QPlainTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.document().setMaximumBlockCount(int(cfg["display"]["max_log_lines"]))
        font = QtGui.QFont("Monospace")
        font.setStyleHint(QtGui.QFont.TypeWriter)
        self.log_text.setFont(font)
        log_lay.addWidget(self.log_text)
        left_lay.addWidget(log_box, 3)

        # ---------------- Right ----------------
        right = QtWidgets.QWidget()
        right_lay = QtWidgets.QVBoxLayout(right)
        right_lay.setContentsMargins(2, 2, 2, 2)

        title = QtWidgets.QLabel("Live vehicle attitude")
        title.setAlignment(QtCore.Qt.AlignCenter)
        title.setStyleSheet("font-size: 18px; font-weight: 700;")
        right_lay.addWidget(title)

        self.view3d = Vtol3DView()
        right_lay.addWidget(self.view3d, 1)

        self.orientation_text = QtWidgets.QLabel("Roll 0.0°   Pitch 0.0°   Yaw 0.0°")
        self.orientation_text.setAlignment(QtCore.Qt.AlignCenter)
        self.orientation_text.setStyleSheet("font-size: 20px; font-weight: 700; padding: 10px;")
        right_lay.addWidget(self.orientation_text)

        splitter.addWidget(left)
        splitter.addWidget(right)
        splitter.setSizes([900, 900])

        # ROS
        self.ros_node = DashboardRosNode(cfg, self.data, self.append_log)

        # Optional launch stdout file tail
        log_file = cfg.get("logs", {}).get("tail_file", "")
        self.log_tail = LogFileTail(log_file)
        self.log_tail.line.connect(self.append_log)

        self.ros_timer = QtCore.QTimer(self)
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(10)   # callback handling up to ~100 Hz

        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_ui)
        self.ui_timer.start(int(1000 / float(cfg["display"]["ui_hz"])))

        self.tail_timer = QtCore.QTimer(self)
        self.tail_timer.timeout.connect(self.log_tail.poll)
        self.tail_timer.start(100)

        self.append_log("[GUI] VTOL dashboard started")

    def append_log(self, line):
        if not line:
            return
        self.log_text.appendPlainText(line)
        sb = self.log_text.verticalScrollBar()
        sb.setValue(sb.maximum())

    def spin_ros(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def refresh_ui(self):
        d = self.data

        # Metrics
        self.m["N"].set_value(d.n)
        self.m["E"].set_value(d.e)
        self.m["ALT"].set_value(-d.d)
        self.m["VN"].set_value(d.vn)
        self.m["VE"].set_value(d.ve)
        self.m["VZ"].set_value(d.vd)

        self.m["ROLL"].set_value(math.degrees(d.roll), "{:.1f}")
        self.m["PITCH"].set_value(math.degrees(d.pitch), "{:.1f}")
        self.m["YAW"].set_value(math.degrees(d.yaw), "{:.1f}")

        if d.first_armed_monotonic is None:
            flight_s = 0.0
        else:
            flight_s = max(0.0, time.monotonic() - d.first_armed_monotonic)
        mm = int(flight_s // 60)
        ss = int(flight_s % 60)
        self.m["TIME"].set_value(f"{mm:02d}:{ss:02d}")
        self.m["STATE"].set_value(d.mission_state)

        progress = 100.0 * path_progress_fraction(
            d.n, d.e, self.cfg["path"]["waypoints_ned"])
        self.m["PROGRESS"].set_value(progress, "{:.1f}")

        # Path
        self.trace_n.append(d.n)
        self.trace_e.append(d.e)
        self.actual_curve.setData(list(self.trace_e), list(self.trace_n))
        self.current_dot.setData([d.e], [d.n])

        # Transition
        self.t["AIRSPEED"].set_value(d.airspeed)
        self.t["LIFT"].set_value(d.lift)
        self.t["DRAG"].set_value(d.drag)
        self.t["G"].set_value(d.g_force, "{:.2f}")

        if d.transition_active:
            direction = "MC → FW" if d.transition_to_fw else "FW → MC"
            mode = f"TRANSITION {direction}"
        else:
            mode = {1: "MULTICOPTER", 2: "FIXED WING"}.get(d.vehicle_type, "UNKNOWN")
        self.t["MODE"].set_value(mode)

        arm_text = "ARMED" if d.armed else "DISARMED"
        if d.failsafe:
            arm_text += " / FAILSAFE"
        self.t["ARMED"].set_value(arm_text)
        self.transition_bar.setValue(int(clamp(d.transition_pct, 0.0, 100.0) * 10))

        # Battery
        self.b["V"].set_value(d.batt_v)
        self.b["A"].set_value(d.batt_a)
        self.b["REM"].set_value(d.batt_remaining, "{:.0f}")

        # 3D attitude
        self.view3d.update_attitude(d.q)
        self.orientation_text.setText(
            f"Roll {math.degrees(d.roll):.1f}°   "
            f"Pitch {math.degrees(d.pitch):.1f}°   "
            f"Yaw {math.degrees(d.yaw):.1f}°"
        )

    def closeEvent(self, event):
        try:
            self.ros_node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()
        event.accept()




def main(args=None):
    print("[VTOL GUI] Starting dashboard")

    cfg = CONFIG

    rclpy.init(args=args)

    app = QtWidgets.QApplication([sys.argv[0]])
    app.setStyle("Fusion")

    win = DashboardWindow(cfg)
    win.show()

    rc = app.exec_()

    sys.exit(rc)


if __name__ == "__main__":
    main()
