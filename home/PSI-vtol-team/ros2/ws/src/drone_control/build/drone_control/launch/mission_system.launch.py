from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    common_env = {
        "PYTHONOPTIMIZE": "1",
    }

    vehicle_local_position_topic = LaunchConfiguration(
        "vehicle_local_position_topic"
    )
    vehicle_status_topic = LaunchConfiguration(
        "vehicle_status_topic"
    )

    local_position_remapping = [
        (
            "/fmu/out/vehicle_local_position_v1",
            vehicle_local_position_topic,
        ),
    ]

    vehicle_status_remapping = [
        (
            "/fmu/out/vehicle_status_v1",
            vehicle_status_topic,
        ),
    ]

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("realsense2_camera"),
                    "launch",
                    "rs_launch.py",
                ]
            )
        ),
        launch_arguments={
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "vehicle_local_position_topic",
            default_value="/fmu/out/vehicle_local_position_v1",
            description="PX4 VehicleLocalPosition topic",
        ),

        DeclareLaunchArgument(
            "vehicle_status_topic",
            default_value="/fmu/out/vehicle_status_v1",
            description="PX4 VehicleStatus topic",
        ),

        realsense_launch,

        Node(
            package="drone_control",
            executable="setpoint_mux",
            name="setpoint_mux",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            remappings=local_position_remapping,
        ),

        Node(
            package="drone_control",
            executable="mission_manager",
            name="mission_manager",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
        ),

        Node(
            package="drone_control",
            executable="generator_tracking",
            name="generator_tracking",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            remappings=(
                local_position_remapping
                + vehicle_status_remapping
            ),
        ),

        Node(
            package="drone_control",
            executable="vertiport_tracking",
            name="vertiport_tracking",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            remappings=local_position_remapping,
        ),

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
                    "confidence_threshold": 0.4,
                    "target_class_id": 0,
                }
            ],
        ),

        Node(
            package="drone_vision",
            executable="target_depth_estimator",
            name="target_depth_estimator",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "bbox_topic": "/vision/yolo_bbox",
                    "depth_topic": (
                        "/camera/camera/"
                        "aligned_depth_to_color/image_raw"
                    ),
                    "output_topic": "/vision/target_camera_xyz",
                    "horizontal_fov": 1.3962634,
                    "patch_radius": 3,
                }
            ],
        ),

        Node(
            package="drone_vision",
            executable="target_camera_to_ned",
            name="target_camera_to_ned",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "camera_point_topic": "/vision/target_camera_xyz",
                    "output_topic": "/target/ned",
                    "camera_forward_offset_m": 0.35,
                    "camera_right_offset_m": 0.0,
                    "camera_down_offset_m": 0.08,
                }
            ],
            remappings=local_position_remapping,
        ),
    ])
