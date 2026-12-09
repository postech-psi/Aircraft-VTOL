"""Single-marker ONE YOLO launch; uses the existing vision node/file names."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/vtol/camera"),
        DeclareLaunchArgument("depth_topic", default_value="/vtol/depth"),
        DeclareLaunchArgument("status_timeout_s", default_value="5.0",
                             description="Status reception timeout for slow SITL; lower for hardware."),
        DeclareLaunchArgument("marker_timeout_s", default_value="2.5",
                             description="Marker reception timeout for CPU SITL; use 0.7 for fast hardware vision."),
        DeclareLaunchArgument("confidence_threshold", default_value="0.5",
                             description="Shared YOLO detector and landing confidence threshold."),
        DeclareLaunchArgument(
            "model_path",
            default_value="/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt",
        ),
        Node(package="drone_control", executable="q_setpoint_mux",
             name="setpoint_mux", output="screen"),
        Node(package="drone_control", executable="q_supervision",
             name="mission_manager", output="screen"),
        Node(package="drone_control", executable="q_safety",
             name="safety", output="screen", parameters=[{
                 "vehicle_status_timeout_s": ParameterValue(LaunchConfiguration("status_timeout_s"), value_type=float),
                 "land_status_timeout_s": ParameterValue(LaunchConfiguration("status_timeout_s"), value_type=float),
             }]),
        Node(package="drone_control", executable="q_one_yolo",
             name="one_yolo", output="screen", parameters=[{
                 "vehicle_status_timeout_s": ParameterValue(LaunchConfiguration("status_timeout_s"), value_type=float),
                 "marker_timeout_s": ParameterValue(LaunchConfiguration("marker_timeout_s"), value_type=float),
                 "minimum_confidence": ParameterValue(LaunchConfiguration("confidence_threshold"), value_type=float),
             }]),
        Node(
            package="drone_vision", executable="yolo_detector", name="yolo_detector",
            output="screen", additional_env={
                "OMP_NUM_THREADS": "2", "OMP_THREAD_LIMIT": "2",
                "MKL_NUM_THREADS": "2", "OPENBLAS_NUM_THREADS": "1",
            }, parameters=[{
                "image_topic": LaunchConfiguration("image_topic"),
                "model_path": LaunchConfiguration("model_path"),
                "confidence_threshold": ParameterValue(LaunchConfiguration("confidence_threshold"), value_type=float),
                "target_class_id": 0,
                "secondary_target_class_id": -1,
                "bbox_topic": "/vision/yolo_bbox",
            }],
        ),
        Node(
            package="drone_vision", executable="target_depth_estimator",
            name="target_depth_estimator", output="screen", parameters=[{
                "bbox_topic": "/vision/yolo_bbox",
                "depth_topic": LaunchConfiguration("depth_topic"),
                "output_topic": "/vision/target_camera_xyz",
                "horizontal_fov": 1.3962634,
                "patch_radius": 3,
            }],
        ),
        Node(
            package="drone_vision", executable="target_camera_to_ned",
            name="target_camera_to_ned", output="screen", parameters=[{
                "camera_point_topic": "/vision/target_camera_xyz",
                "output_topic": "/target/ned",
            }],
        ),
    ])
