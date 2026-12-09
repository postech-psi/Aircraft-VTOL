from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            # ==================================================
            # 1. 드론 제어 노드
            # ==================================================
            Node(
                package="drone_control",
                executable="q_setpoint_mux",
                name="setpoint_mux",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_generator_tracking",
                name="generator_tracking",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_vertiport_tracking",
                name="vertiport_tracking",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_supervision",
                name="mission_manager",
                output="screen",
                emulate_tty=True,
            ),

            # ==================================================
            # 2. YOLO 검출
            # /camera/camera/color/image_raw -> /vision/yolo_bbox
            # ==================================================
            Node(
                package="drone_vision",
                executable="yolo_detector",
                name="yolo_detector",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "image_topic": "/camera/camera/color/image_raw",
                        "model_path": (
                            "/workspace/ros2/ws/src/"
                            "drone_vision/models/aruco_best.pt"
                        ),
                        "confidence_threshold": 0.5,
                        "target_class_id": 0,
                    }
                ],
            ),

            # ==================================================
            # 3. YOLO bbox + depth로 카메라 XYZ 계산
            #
            # /vision/yolo_bbox
            # /camera/camera/aligned_depth_to_color/image_raw
            #       ↓
            # /vision/target_camera_xyz
            # ==================================================
            Node(
                package="drone_vision",
                executable="target_depth_estimator",
                name="target_depth_estimator",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "bbox_topic": "/vision/yolo_bbox",
                        "depth_topic": "/camera/camera/aligned_depth_to_color/image_raw",
                        "output_topic": (
                            "/vision/target_camera_xyz"
                        ),
                        "horizontal_fov": 1.3962634,
                        "patch_radius": 3,
                    }
                ],
            ),

            # ==================================================
            # 4. 카메라 XYZ를 PX4 local NED로 변환
            #
            # /vision/target_camera_xyz
            # /fmu/out/vehicle_local_position_v1
            #       ↓
            # /target/ned
            # ==================================================
            Node(
                package="drone_vision",
                executable="target_camera_to_ned",
                name="target_camera_to_ned",
                output="screen",
                emulate_tty=True,
            ),
            Node(
                package="drone_vision",
                executable="vision_gps_comparison_logger",
                name="vision_gps_comparison_logger",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "csv_path": "/workspace/ros2/ws/vision_gps_comparison.csv",
                        "log_rate_hz": 10.0,
                        "vision_timeout_s": 0.5,

                        "use_marker_gps": False,
                    }
                ],
            ),
            Node(
                package="drone_control",
                executable="q_wp1_test",
                name="wp1_test",
                output="screen",
                emulate_tty=True,
                
            ),
            Node(
                package="drone_control",
                executable="q_safety",
                name="safety",
                output="screen",
            ),
            Node(
                package="drone_control",
                executable="q_wp2_stop",
                name="wp2_stop",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_wp3_test",
                name="wp3_test",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_wp2_test",
                name="wp2_test",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_generator_tracking_half",
                name="generator_tracking_half",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_generator_tracking_new_half",
                name="generator_tracking_new_half",
                output="screen",
                emulate_tty=True,
            ),
        ]
    )
