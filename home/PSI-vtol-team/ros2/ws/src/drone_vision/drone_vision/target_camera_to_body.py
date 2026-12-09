from __future__ import annotations

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class TargetCameraToBody(Node):
    """Camera optical XYZ -> aircraft Body FRD target.

    IMPORTANT:
    This node intentionally does NOT convert the target to North/East/NED.

    RealSense/Gazebo camera mounting assumed:
      - camera looks straight DOWN
      - TOP of image points to aircraft/Pixhawk FRONT
      - RIGHT of image points to aircraft RIGHT

    Camera optical:
      Xc + = image right
      Yc + = image down
      Zc + = camera viewing direction

    Body FRD:
      F + = aircraft forward
      R + = aircraft right
      D + = aircraft down

    Therefore:
      F = -Yc
      R = +Xc
      D = +Zc

    Output /target/body:
      [forward_m, right_m, down_m, valid]
    """

    def __init__(self) -> None:
        super().__init__("target_camera_to_body")

        self.declare_parameter(
            "camera_point_topic",
            "/vision/target_camera_xyz",
        )
        self.declare_parameter(
            "output_topic",
            "/target/body",
        )

        # Camera optical-centre location relative to the vehicle body
        # reference point, expressed in FRD.
        self.declare_parameter("camera_forward_offset_m", 0.0)
        self.declare_parameter("camera_right_offset_m", 0.0)
        self.declare_parameter("camera_down_offset_m", 0.0)

        self.camera_point_topic = str(
            self.get_parameter("camera_point_topic").value
        )
        self.output_topic = str(
            self.get_parameter("output_topic").value
        )

        self.camera_offset_body = np.array(
            [
                float(
                    self.get_parameter(
                        "camera_forward_offset_m"
                    ).value
                ),
                float(
                    self.get_parameter(
                        "camera_right_offset_m"
                    ).value
                ),
                float(
                    self.get_parameter(
                        "camera_down_offset_m"
                    ).value
                ),
            ],
            dtype=float,
        )

        # Camera optical [X right, Y image-down, Z viewing]
        # -> Body FRD [Forward, Right, Down].
        self.r_body_camera = np.array(
            [
                [0.0, -1.0, 0.0],
                [1.0,  0.0, 0.0],
                [0.0,  0.0, 1.0],
            ],
            dtype=float,
        )

        self.create_subscription(
            PointStamped,
            self.camera_point_topic,
            self.camera_callback,
            10,
        )

        self.pub = self.create_publisher(
            Float32MultiArray,
            self.output_topic,
            10,
        )

        self.get_logger().info(
            "target_camera_to_body started. "
            "/target/body = [Forward, Right, Down, valid]"
        )

    def camera_callback(self, msg: PointStamped) -> None:
        p_camera = np.array(
            [msg.point.x, msg.point.y, msg.point.z],
            dtype=float,
        )

        if (
            not np.all(np.isfinite(p_camera))
            or p_camera[2] <= 0.05
        ):
            return

        p_body = (
            self.r_body_camera @ p_camera
            + self.camera_offset_body
        )

        out = Float32MultiArray()
        out.data = [
            float(p_body[0]),
            float(p_body[1]),
            float(p_body[2]),
            1.0,
        ]
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetCameraToBody()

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
