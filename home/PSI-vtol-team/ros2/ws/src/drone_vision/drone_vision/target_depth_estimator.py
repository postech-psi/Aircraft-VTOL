from __future__ import annotations

import math
from typing import Optional

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray


class TargetDepthEstimator(Node):
    """YOLO bbox center + aligned depth -> camera optical XYZ [m].

    Camera optical frame:
      +X = image right
      +Y = image down
      +Z = camera viewing direction

    The SAME source is used for Gazebo and RealSense.
    Only input topics are different in the launch files.
    """

    def __init__(self) -> None:
        super().__init__("target_depth_estimator")

        self.declare_parameter("bbox_topic", "/vision/yolo_bbox")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("output_topic", "/vision/target_camera_xyz")

        self.declare_parameter("patch_radius", 3)
        self.declare_parameter("depth_scale", 0.0)  # 0 = auto
        self.declare_parameter("min_depth_m", 0.05)
        self.declare_parameter("max_depth_m", 20.0)
        self.declare_parameter("fallback_horizontal_fov_rad", 1.3962634)

        self.bbox_topic = str(self.get_parameter("bbox_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.camera_info_topic = str(
            self.get_parameter("camera_info_topic").value
        )
        self.output_topic = str(self.get_parameter("output_topic").value)

        self.patch_radius = int(self.get_parameter("patch_radius").value)
        self.depth_scale_param = float(
            self.get_parameter("depth_scale").value
        )
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)
        self.fallback_hfov = float(
            self.get_parameter("fallback_horizontal_fov_rad").value
        )

        self.bridge = CvBridge()
        self.latest_bbox: Optional[tuple[float, float]] = None
        self.latest_info: Optional[CameraInfo] = None
        self.warned_fallback = False

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            Float32MultiArray,
            self.bbox_topic,
            self.bbox_callback,
            10,
        )
        self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            sensor_qos,
        )
        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            sensor_qos,
        )

        self.point_pub = self.create_publisher(
            PointStamped,
            self.output_topic,
            10,
        )

        self.get_logger().info(
            "target_depth_estimator started: "
            f"depth={self.depth_topic}, info={self.camera_info_topic}"
        )

    def bbox_callback(self, msg: Float32MultiArray) -> None:
        # Existing YOLO format:
        # [valid, class_id, conf, cx, cy, bbox_w, bbox_h, image_w, image_h]
        if len(msg.data) < 9 or float(msg.data[0]) < 0.5:
            self.latest_bbox = None
            return

        self.latest_bbox = (
            float(msg.data[3]),
            float(msg.data[4]),
        )

    def camera_info_callback(self, msg: CameraInfo) -> None:
        if len(msg.k) >= 9 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.latest_info = msg

    def depth_scale(self, msg: Image, raw: np.ndarray) -> float:
        if self.depth_scale_param > 0.0:
            return self.depth_scale_param

        encoding = str(msg.encoding).upper()

        # RealSense aligned depth is normally uint16 millimetres.
        if "16U" in encoding or np.issubdtype(raw.dtype, np.integer):
            return 0.001

        # Gazebo float depth is normally already metres.
        return 1.0

    def intrinsics(
        self,
        image_w: int,
        image_h: int,
    ) -> tuple[float, float, float, float]:
        info = self.latest_info

        if info is not None:
            info_w = max(1, int(info.width))
            info_h = max(1, int(info.height))
            sx = float(image_w) / float(info_w)
            sy = float(image_h) / float(info_h)

            return (
                float(info.k[0]) * sx,
                float(info.k[4]) * sy,
                float(info.k[2]) * sx,
                float(info.k[5]) * sy,
            )

        if not self.warned_fallback:
            self.warned_fallback = True
            self.get_logger().warn(
                "CameraInfo not received yet; using fallback FOV."
            )

        fx = image_w / (
            2.0 * math.tan(self.fallback_hfov / 2.0)
        )
        vfov = 2.0 * math.atan(
            math.tan(self.fallback_hfov / 2.0)
            * float(image_h)
            / float(image_w)
        )
        fy = image_h / (2.0 * math.tan(vfov / 2.0))
        return fx, fy, image_w / 2.0, image_h / 2.0

    def depth_callback(self, msg: Image) -> None:
        if self.latest_bbox is None:
            return

        try:
            raw = np.asarray(
                self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding="passthrough",
                )
            )
        except Exception as exc:
            self.get_logger().warn(
                f"depth image conversion failed: {exc}"
            )
            return

        if raw.ndim < 2:
            return

        h, w = raw.shape[:2]
        u = int(round(self.latest_bbox[0]))
        v = int(round(self.latest_bbox[1]))

        if not (0 <= u < w and 0 <= v < h):
            return

        r = self.patch_radius
        patch = raw[
            max(0, v-r):min(h, v+r+1),
            max(0, u-r):min(w, u+r+1),
        ].astype(np.float32, copy=False)

        patch_m = patch * self.depth_scale(msg, raw)

        valid = patch_m[np.isfinite(patch_m)]
        valid = valid[
            (valid >= self.min_depth_m)
            & (valid <= self.max_depth_m)
        ]

        if valid.size == 0:
            return

        z_cam = float(np.median(valid))
        fx, fy, cx, cy = self.intrinsics(w, h)

        if fx <= 0.0 or fy <= 0.0:
            return

        # Pinhole back-projection:
        # pixel + depth -> one 3-D point in camera optical frame.
        x_cam = (float(u) - cx) * z_cam / fx
        y_cam = (float(v) - cy) * z_cam / fy

        out = PointStamped()
        out.header = msg.header
        out.header.frame_id = "camera_optical_frame"
        out.point.x = float(x_cam)
        out.point.y = float(y_cam)
        out.point.z = float(z_cam)

        self.point_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetDepthEstimator()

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
