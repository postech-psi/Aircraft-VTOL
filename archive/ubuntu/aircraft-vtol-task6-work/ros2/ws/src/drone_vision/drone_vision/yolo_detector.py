import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String
from cv_bridge import CvBridge

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


class YoloDetector(Node):
    """One inference pass, with independent primary and secondary class outputs."""

    def __init__(self):
        super().__init__("yolo_detector")
        self.declare_parameter("image_topic", "/vtol/camera")
        self.declare_parameter("model_path", "/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt")
        self.declare_parameter("confidence_threshold", 0.5)
        self.declare_parameter("target_class_id", 0)
        self.declare_parameter("bbox_topic", "/vision/yolo_bbox")
        self.declare_parameter("status_topic", "/vision/yolo_status")
        self.declare_parameter("annotated_image_topic", "/vision/yolo_annotated_image")
        self.declare_parameter("secondary_target_class_id", -1)
        self.declare_parameter("secondary_bbox_topic", "/two_yolo/large_bbox")

        self.image_topic = self.get_parameter("image_topic").value
        self.model_path = self.get_parameter("model_path").value
        self.conf_th = float(self.get_parameter("confidence_threshold").value)
        self.target_class_id = int(self.get_parameter("target_class_id").value)
        self.bbox_topic = self.get_parameter("bbox_topic").value
        self.status_topic = self.get_parameter("status_topic").value
        self.annotated_image_topic = self.get_parameter("annotated_image_topic").value
        self.secondary_target_class_id = int(self.get_parameter("secondary_target_class_id").value)
        self.secondary_bbox_topic = self.get_parameter("secondary_bbox_topic").value

        if YOLO is None:
            raise RuntimeError("ultralytics is not installed inside ros2-vision")
        self.bridge = CvBridge()
        self.model = YOLO(self.model_path)
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1,
        )
        self.create_subscription(Image, self.image_topic, self.image_callback, image_qos)
        self.bbox_pub = self.create_publisher(Float32MultiArray, self.bbox_topic, 10)
        self.secondary_bbox_pub = self.create_publisher(
            Float32MultiArray, self.secondary_bbox_topic, 10
        )
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.annotated_pub = self.create_publisher(Image, self.annotated_image_topic, 10)
        self.last_log_time = 0.0
        self.get_logger().info(
            f"YOLO class {self.target_class_id} -> {self.bbox_topic}; "
            f"class {self.secondary_target_class_id} -> {self.secondary_bbox_topic}"
        )

    @staticmethod
    def bbox_message(detection, width, height):
        out = Float32MultiArray()
        if detection is None:
            out.data = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(width), float(height)]
            return out
        out.data = [
            1.0, float(detection["cls_id"]), float(detection["conf"]),
            0.5 * (detection["x1"] + detection["x2"]),
            0.5 * (detection["y1"] + detection["y2"]),
            detection["x2"] - detection["x1"],
            detection["y2"] - detection["y1"],
            float(width), float(height),
        ]
        return out

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"cv_bridge conversion failed: {exc}")
            return
        annotated = frame.copy()
        best = {}
        accepted = {self.target_class_id, self.secondary_target_class_id}
        for result in self.model.predict(source=frame, conf=self.conf_th, verbose=False):
            if result.boxes is None:
                continue
            for box in result.boxes:
                cls_id = int(box.cls[0].item())
                conf = float(box.conf[0].item())
                if cls_id not in accepted:
                    continue
                x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                detection = dict(cls_id=cls_id, conf=conf, x1=x1, y1=y1, x2=x2, y2=y2)
                if cls_id not in best or conf > best[cls_id]["conf"]:
                    best[cls_id] = detection
                color = (0, 255, 0) if cls_id == self.target_class_id else (0, 165, 255)
                cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
                cv2.putText(annotated, f"class={cls_id} conf={conf:.2f}",
                            (int(x1), max(20, int(y1) - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        annotated_msg.header = msg.header
        self.annotated_pub.publish(annotated_msg)
        self.bbox_pub.publish(self.bbox_message(best.get(self.target_class_id), msg.width, msg.height))
        if self.secondary_target_class_id >= 0:
            self.secondary_bbox_pub.publish(
                self.bbox_message(best.get(self.secondary_target_class_id), msg.width, msg.height)
            )
        now = time.monotonic()
        if now - self.last_log_time >= 1.0:
            self.last_log_time = now
            status = String()
            found = [f"class={k} conf={v['conf']:.2f}" for k, v in sorted(best.items())]
            status.data = "DETECTED " + ", ".join(found) if found else "NO_DETECTION"
            self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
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

