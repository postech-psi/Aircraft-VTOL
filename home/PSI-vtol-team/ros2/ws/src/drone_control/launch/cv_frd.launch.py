from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    start_realsense = LaunchConfiguration("start_realsense")

    camera_forward = LaunchConfiguration("camera_forward_offset_m")
    camera_right = LaunchConfiguration("camera_right_offset_m")
    camera_down = LaunchConfiguration("camera_down_offset_m")

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("realsense2_camera"),
                    "launch",
                    "rs_launch.py",
                ]
            )
        ),
        condition=IfCondition(start_realsense),
        launch_arguments={
            "camera_namespace": "camera",
            "camera_name": "camera",
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
            "pointcloud.enable": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_realsense",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "camera_forward_offset_m",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "camera_right_offset_m",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "camera_down_offset_m",
                default_value="0.0",
            ),

            # Start RealSense unless already running elsewhere.
            realsense,

            # Existing control infrastructure.
            # Real flight keeps normal 0.5 s defaults.
            Node(
                package="drone_control",
                executable="q_setpoint_mux",
                name="setpoint_mux",
                output="screen",
            ),
            Node(
                package="drone_control",
                executable="q_safety",
                name="safety_monitor",
                output="screen",
            ),

            # CV test state machine:
            # 5 m takeoff -> body Forward +8 m -> CV landing
            Node(
                package="drone_control",
                executable="q_cv_landing_test",
                name="cv_landing_test",
                output="screen",
                parameters=[
                    {
                        "takeoff_altitude_m": 5.0,
                        "forward_distance_m": 8.0,
                        "right_distance_m": 0.0,
                        "local_position_timeout_s": 0.5,
                    }
                ],
            ),

            # FRD landing controller
            Node(
                package="drone_control",
                executable="q_cv_frd_tracking",
                name="cv_frd_tracking",
                output="screen",
                parameters=[
                    {
                        "local_position_timeout_s": 0.5,
                        "target_timeout_s": 1.0,
                        "px4_land_handoff_height_m": 1.0,
                        "px4_land_handoff_xy_error_m": 0.65,
                    }
                ],
            ),

            # Vision: RealSense RGB -> YOLO
            Node(
                package="drone_vision",
                executable="yolo_detector",
                name="yolo_detector",
                output="screen",
                parameters=[
                    {
                        "image_topic": "/camera/camera/color/image_raw",
                        "model_path": (
                            "/workspace/ros2/ws/src/"
                            "drone_vision/models/aruco_best.pt"
                        ),
                        "confidence_threshold": 0.30,
                        "target_class_id": 0,
                    }
                ],
            ),

            # YOLO bbox + aligned RealSense depth + CameraInfo -> camera XYZ
            Node(
                package="drone_vision",
                executable="target_depth_estimator",
                name="target_depth_estimator",
                output="screen",
                parameters=[
                    {
                        "bbox_topic": "/vision/yolo_bbox",
                        "depth_topic": (
                            "/camera/camera/"
                            "aligned_depth_to_color/image_raw"
                        ),
                        "camera_info_topic": (
                            "/camera/camera/color/camera_info"
                        ),
                        "output_topic": "/vision/target_camera_xyz",
                        "depth_scale": 0.0,
                    }
                ],
            ),

            # Camera XYZ -> aircraft Body FRD
            Node(
                package="drone_vision",
                executable="target_camera_to_body",
                name="target_camera_to_body",
                output="screen",
                parameters=[
                    {
                        "camera_point_topic": "/vision/target_camera_xyz",
                        "output_topic": "/target/body",
                        "camera_forward_offset_m": ParameterValue(
                            camera_forward,
                            value_type=float,
                        ),
                        "camera_right_offset_m": ParameterValue(
                            camera_right,
                            value_type=float,
                        ),
                        "camera_down_offset_m": ParameterValue(
                            camera_down,
                            value_type=float,
                        ),
                    }
                ],
            ),
        ]
    )
