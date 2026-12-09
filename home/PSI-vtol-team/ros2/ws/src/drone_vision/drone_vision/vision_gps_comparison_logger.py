"""ROS2 logger for ArUco/YOLO vision position validation against known/GNSS truth.

Expected orange-fix pipeline:
    /vision/target_camera_xyz       geometry_msgs/PointStamped
    /target/ned                     std_msgs/Float32MultiArray
        data[0:3] = estimated marker absolute PX4 Local NED [N,E,D]
    /fmu/out/vehicle_local_position_v1 px4_msgs/VehicleLocalPosition
    /fmu/out/vehicle_gps_position   px4_msgs/SensorGps

The straight generator supplied with this file additionally publishes:
    /vision_validation/marker_truth_ned  std_msgs/Float32MultiArray
        data[0:3] = known physical marker ground position in PX4 Local NED.

CSV output contains three comparisons:
  1) vision absolute marker NED vs known marker Local-NED truth,
  2) vision relative vector vs known-marker-minus-vehicle Local-NED vector,
  3) optional vision relative vector vs drone-GNSS-to-marker-GNSS vector.

The GNSS comparison is independent of the PX4 local-position origin, but its
accuracy is limited by the quality of both the drone GNSS and marker survey.
"""

from __future__ import annotations

import csv
import math
import os
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import SensorGps, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import Float32MultiArray, String


NAN3 = np.array([math.nan, math.nan, math.nan], dtype=float)


class VisionGpsComparisonLogger(Node):
    def __init__(self) -> None:
        super().__init__("vision_gps_comparison_logger")

        self.declare_parameter("csv_path", "vision_gps_comparison.csv")
        self.declare_parameter("log_rate_hz", 10.0)
        self.declare_parameter("vision_timeout_s", 0.5)
        self.declare_parameter("target_ned_topic", "/target/ned")
        self.declare_parameter("camera_xyz_topic", "/vision/target_camera_xyz")
        self.declare_parameter(
            "marker_truth_topic", "/vision_validation/marker_truth_ned"
        )
        self.declare_parameter(
            "local_position_topic", "/fmu/out/vehicle_local_position_v1"
        )
        self.declare_parameter("gps_topic", "/fmu/out/vehicle_gps_position")
        self.declare_parameter("mission_state_topic", "/mission/state")

        # Optional independently surveyed marker GNSS location.
        self.declare_parameter("use_marker_gps", False)
        self.declare_parameter("marker_lat_deg", 0.0)
        self.declare_parameter("marker_lon_deg", 0.0)
        self.declare_parameter("use_marker_altitude", False)
        self.declare_parameter("marker_alt_msl_m", 0.0)

        self.log_rate_hz = float(self.get_parameter("log_rate_hz").value)
        self.vision_timeout_s = float(self.get_parameter("vision_timeout_s").value)
        if self.log_rate_hz <= 0.0:
            raise ValueError("log_rate_hz must be positive")
        if self.vision_timeout_s <= 0.0:
            raise ValueError("vision_timeout_s must be positive")

        self.use_marker_gps = bool(self.get_parameter("use_marker_gps").value)
        self.marker_lat_deg = float(self.get_parameter("marker_lat_deg").value)
        self.marker_lon_deg = float(self.get_parameter("marker_lon_deg").value)
        self.use_marker_altitude = bool(
            self.get_parameter("use_marker_altitude").value
        )
        self.marker_alt_msl_m = float(
            self.get_parameter("marker_alt_msl_m").value
        )

        self.current_local: Optional[np.ndarray] = None
        self.current_yaw = math.nan
        self.current_gps: Optional[dict] = None
        self.marker_truth_ned: Optional[np.ndarray] = None
        self.vision_target_ned: Optional[np.ndarray] = None
        self.vision_valid_from_msg = False
        self.last_vision_monotonic = -math.inf
        self.camera_xyz: Optional[np.ndarray] = None
        self.last_camera_monotonic = -math.inf
        self.mission_state = ""

        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        truth_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            VehicleLocalPosition,
            str(self.get_parameter("local_position_topic").value),
            self.local_callback,
            px4_qos,
        )
        self.create_subscription(
            SensorGps,
            str(self.get_parameter("gps_topic").value),
            self.gps_callback,
            px4_qos,
        )
        self.create_subscription(
            Float32MultiArray,
            str(self.get_parameter("target_ned_topic").value),
            self.target_ned_callback,
            10,
        )
        self.create_subscription(
            PointStamped,
            str(self.get_parameter("camera_xyz_topic").value),
            self.camera_xyz_callback,
            10,
        )
        self.create_subscription(
            Float32MultiArray,
            str(self.get_parameter("marker_truth_topic").value),
            self.marker_truth_callback,
            truth_qos,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("mission_state_topic").value),
            self.mission_state_callback,
            10,
        )

        self.start_monotonic = time.monotonic()
        self.csv_path = self._open_csv_path(
            str(self.get_parameter("csv_path").value)
        )
        self.csv_file = open(self.csv_path, "w", newline="", buffering=1)
        self.writer = csv.DictWriter(self.csv_file, fieldnames=self._fieldnames())
        self.writer.writeheader()

        self.timer = self.create_timer(1.0 / self.log_rate_hz, self.log_row)

        self.get_logger().info(f"CSV logging to: {self.csv_path}")
        if self.use_marker_gps:
            self.get_logger().info(
                "Marker GNSS comparison enabled: "
                f"lat={self.marker_lat_deg:.8f}, lon={self.marker_lon_deg:.8f}, "
                f"alt={'enabled' if self.use_marker_altitude else 'disabled'}"
            )
        else:
            self.get_logger().info(
                "Marker GNSS comparison disabled. Local-NED truth comparison still works."
            )

    @staticmethod
    def _fieldnames() -> list[str]:
        return [
            "time_s",
            "mission_state",
            "vision_valid",
            "vision_age_s",
            "camera_age_s",
            "drone_local_n_m",
            "drone_local_e_m",
            "drone_local_d_m",
            "drone_yaw_rad",
            "camera_x_m",
            "camera_y_m",
            "camera_z_m",
            "marker_truth_n_m",
            "marker_truth_e_m",
            "marker_truth_d_m",
            "vision_target_n_m",
            "vision_target_e_m",
            "vision_target_d_m",
            "abs_err_n_m",
            "abs_err_e_m",
            "abs_err_d_m",
            "abs_err_horizontal_m",
            "abs_err_3d_m",
            "vision_rel_n_m",
            "vision_rel_e_m",
            "vision_rel_d_m",
            "truth_rel_local_n_m",
            "truth_rel_local_e_m",
            "truth_rel_local_d_m",
            "local_rel_err_n_m",
            "local_rel_err_e_m",
            "local_rel_err_d_m",
            "local_rel_err_horizontal_m",
            "gps_lat_deg",
            "gps_lon_deg",
            "gps_alt_msl_m",
            "gps_fix_type",
            "gps_satellites_used",
            "gps_rel_n_m",
            "gps_rel_e_m",
            "gps_rel_d_m",
            "gps_rel_horizontal_m",
            "gps_rel_err_n_m",
            "gps_rel_err_e_m",
            "gps_rel_err_d_m",
            "gps_rel_err_horizontal_m",
        ]

    @staticmethod
    def _open_csv_path(raw: str) -> str:
        path = Path(os.path.expanduser(raw))
        if not path.is_absolute():
            path = Path.cwd() / path
        path.parent.mkdir(parents=True, exist_ok=True)
        return str(path)

    def local_callback(self, msg: VehicleLocalPosition) -> None:
        p = np.array([msg.x, msg.y, msg.z], dtype=float)
        if np.all(np.isfinite(p)):
            self.current_local = p
        heading = float(msg.heading)
        if math.isfinite(heading):
            self.current_yaw = heading

    def gps_callback(self, msg: SensorGps) -> None:
        lat = float(msg.latitude_deg)
        lon = float(msg.longitude_deg)
        alt = float(msg.altitude_msl_m)
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return
        self.current_gps = {
            "lat": lat,
            "lon": lon,
            "alt": alt if math.isfinite(alt) else math.nan,
            "fix": int(msg.fix_type),
            "sats": int(msg.satellites_used),
        }

    def target_ned_callback(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 3:
            return
        p = np.array(msg.data[:3], dtype=float)
        if not np.all(np.isfinite(p)):
            return
        valid = True
        if len(msg.data) >= 5:
            valid = float(msg.data[4]) > 0.5
        self.vision_target_ned = p
        self.vision_valid_from_msg = valid
        self.last_vision_monotonic = time.monotonic()

    def camera_xyz_callback(self, msg: PointStamped) -> None:
        p = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)
        if np.all(np.isfinite(p)):
            self.camera_xyz = p
            self.last_camera_monotonic = time.monotonic()

    def marker_truth_callback(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 3:
            return
        p = np.array(msg.data[:3], dtype=float)
        if np.all(np.isfinite(p)):
            first = self.marker_truth_ned is None
            self.marker_truth_ned = p
            if first:
                self.get_logger().info(
                    "Received marker Local-NED truth: "
                    f"N={p[0]:.3f}, E={p[1]:.3f}, D={p[2]:.3f} m"
                )

    def mission_state_callback(self, msg: String) -> None:
        self.mission_state = msg.data.strip()

    @staticmethod
    def geodetic_target_relative_ned(
        drone_lat_deg: float,
        drone_lon_deg: float,
        drone_alt_msl_m: float,
        target_lat_deg: float,
        target_lon_deg: float,
        target_alt_msl_m: Optional[float],
    ) -> np.ndarray:
        """Small-area WGS84 geodetic delta from drone to target in NED meters."""
        a = 6378137.0
        f = 1.0 / 298.257223563
        e2 = f * (2.0 - f)

        lat0 = math.radians(drone_lat_deg)
        dlat = math.radians(target_lat_deg - drone_lat_deg)
        dlon = math.radians(target_lon_deg - drone_lon_deg)

        sin_lat = math.sin(lat0)
        denom = math.sqrt(1.0 - e2 * sin_lat * sin_lat)
        prime_vertical = a / denom
        meridian = a * (1.0 - e2) / (denom**3)

        north = dlat * meridian
        east = dlon * prime_vertical * math.cos(lat0)

        if target_alt_msl_m is None or not math.isfinite(drone_alt_msl_m):
            down = math.nan
        else:
            # NED +D is downward. target-relative altitude = target - drone (Up),
            # therefore Down = drone_altitude - target_altitude.
            down = drone_alt_msl_m - target_alt_msl_m

        return np.array([north, east, down], dtype=float)

    @staticmethod
    def _component_error(a: np.ndarray, b: np.ndarray) -> np.ndarray:
        out = NAN3.copy()
        for i in range(3):
            if math.isfinite(float(a[i])) and math.isfinite(float(b[i])):
                out[i] = float(a[i] - b[i])
        return out

    @staticmethod
    def _horizontal(v: np.ndarray) -> float:
        if math.isfinite(float(v[0])) and math.isfinite(float(v[1])):
            return float(math.hypot(v[0], v[1]))
        return math.nan

    @staticmethod
    def _norm3(v: np.ndarray) -> float:
        if np.all(np.isfinite(v)):
            return float(np.linalg.norm(v))
        return math.nan

    def log_row(self) -> None:
        now = time.monotonic()
        t_s = now - self.start_monotonic
        vision_age = now - self.last_vision_monotonic
        camera_age = now - self.last_camera_monotonic
        vision_valid = (
            self.vision_target_ned is not None
            and self.vision_valid_from_msg
            and vision_age <= self.vision_timeout_s
        )

        local = self.current_local.copy() if self.current_local is not None else NAN3.copy()
        truth = (
            self.marker_truth_ned.copy()
            if self.marker_truth_ned is not None
            else NAN3.copy()
        )
        vision_abs = (
            self.vision_target_ned.copy() if vision_valid else NAN3.copy()
        )
        camera = (
            self.camera_xyz.copy()
            if self.camera_xyz is not None and camera_age <= self.vision_timeout_s
            else NAN3.copy()
        )

        abs_err = self._component_error(vision_abs, truth)
        vision_rel = self._component_error(vision_abs, local)
        truth_rel_local = self._component_error(truth, local)
        local_rel_err = self._component_error(vision_rel, truth_rel_local)

        gps_rel = NAN3.copy()
        gps_rel_err = NAN3.copy()
        gps_lat = gps_lon = gps_alt = math.nan
        gps_fix = gps_sats = math.nan

        if self.current_gps is not None:
            gps_lat = float(self.current_gps["lat"])
            gps_lon = float(self.current_gps["lon"])
            gps_alt = float(self.current_gps["alt"])
            gps_fix = int(self.current_gps["fix"])
            gps_sats = int(self.current_gps["sats"])

            if self.use_marker_gps:
                marker_alt: Optional[float]
                if self.use_marker_altitude:
                    marker_alt = self.marker_alt_msl_m
                else:
                    marker_alt = None
                gps_rel = self.geodetic_target_relative_ned(
                    gps_lat,
                    gps_lon,
                    gps_alt,
                    self.marker_lat_deg,
                    self.marker_lon_deg,
                    marker_alt,
                )
                gps_rel_err = self._component_error(vision_rel, gps_rel)

        row = {
            "time_s": t_s,
            "mission_state": self.mission_state,
            "vision_valid": int(vision_valid),
            "vision_age_s": vision_age if math.isfinite(vision_age) else math.nan,
            "camera_age_s": camera_age if math.isfinite(camera_age) else math.nan,
            "drone_local_n_m": local[0],
            "drone_local_e_m": local[1],
            "drone_local_d_m": local[2],
            "drone_yaw_rad": self.current_yaw,
            "camera_x_m": camera[0],
            "camera_y_m": camera[1],
            "camera_z_m": camera[2],
            "marker_truth_n_m": truth[0],
            "marker_truth_e_m": truth[1],
            "marker_truth_d_m": truth[2],
            "vision_target_n_m": vision_abs[0],
            "vision_target_e_m": vision_abs[1],
            "vision_target_d_m": vision_abs[2],
            "abs_err_n_m": abs_err[0],
            "abs_err_e_m": abs_err[1],
            "abs_err_d_m": abs_err[2],
            "abs_err_horizontal_m": self._horizontal(abs_err),
            "abs_err_3d_m": self._norm3(abs_err),
            "vision_rel_n_m": vision_rel[0],
            "vision_rel_e_m": vision_rel[1],
            "vision_rel_d_m": vision_rel[2],
            "truth_rel_local_n_m": truth_rel_local[0],
            "truth_rel_local_e_m": truth_rel_local[1],
            "truth_rel_local_d_m": truth_rel_local[2],
            "local_rel_err_n_m": local_rel_err[0],
            "local_rel_err_e_m": local_rel_err[1],
            "local_rel_err_d_m": local_rel_err[2],
            "local_rel_err_horizontal_m": self._horizontal(local_rel_err),
            "gps_lat_deg": gps_lat,
            "gps_lon_deg": gps_lon,
            "gps_alt_msl_m": gps_alt,
            "gps_fix_type": gps_fix,
            "gps_satellites_used": gps_sats,
            "gps_rel_n_m": gps_rel[0],
            "gps_rel_e_m": gps_rel[1],
            "gps_rel_d_m": gps_rel[2],
            "gps_rel_horizontal_m": self._horizontal(gps_rel),
            "gps_rel_err_n_m": gps_rel_err[0],
            "gps_rel_err_e_m": gps_rel_err[1],
            "gps_rel_err_d_m": gps_rel_err[2],
            "gps_rel_err_horizontal_m": self._horizontal(gps_rel_err),
        }
        self.writer.writerow(row)

    def destroy_node(self) -> bool:
        try:
            if hasattr(self, "csv_file") and not self.csv_file.closed:
                self.csv_file.flush()
                self.csv_file.close()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionGpsComparisonLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
