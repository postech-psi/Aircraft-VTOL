"""Single-marker ONE YOLO launch; uses the existing vision node/file names."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/camera/camera/color/image_raw"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/camera/aligned_depth_to_color/image_raw"),
        DeclareLaunchArgument(
            "model_path",
            default_value="/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt",
        ),
        Node(package="drone_control", executable="q_setpoint_mux",
             name="setpoint_mux", output="screen"),
        Node(package="drone_control", executable="q_supervision",
             name="mission_manager", output="screen"),
        Node(package="drone_control", executable="q_safety",
             name="safety", output="screen"),
        Node(package="drone_control", executable="q_one_yolo",
             name="one_yolo", output="screen"),
        Node(
            package="drone_vision", executable="yolo_detector", name="yolo_detector",
            output="screen", parameters=[{
                "image_topic": LaunchConfiguration("image_topic"),
                "model_path": LaunchConfiguration("model_path"),
                "confidence_threshold": 0.5,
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
