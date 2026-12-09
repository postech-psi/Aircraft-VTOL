from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    marker_size_arg = DeclareLaunchArgument(
        "marker_size_m",
        default_value="-1.0",
        description="Measured black outer square side length in meters; set before running.",
    )
    vehicle_topic_arg = DeclareLaunchArgument(
        "vehicle_local_position_topic",
        default_value="/fmu/out/vehicle_local_position_v1",
        description="PX4 VehicleLocalPosition output topic",
    )
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
            )
        ),
        launch_arguments={
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
        }.items(),
    )
    aruco_pnp = Node(
        package="drone_vision",
        executable="aruco23_pnp_ned",
        name="aruco23_pnp_ned",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "image_topic": "/camera/camera/color/image_raw",
                "camera_info_topic": "/camera/camera/color/camera_info",
                "local_position_topic": LaunchConfiguration("vehicle_local_position_topic"),
                "attitude_topic": "/fmu/out/vehicle_attitude",
                "target_ned_topic": "/target/ned",
                "marker_size_m": ParameterValue(LaunchConfiguration("marker_size_m"), value_type=float),
                "camera_offset_forward_m": 0.35,
                "camera_offset_right_m": 0.0,
                "camera_offset_down_m": 0.08,
                "camera_to_body_rotation": [-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0],
            }
        ],
    )
    return LaunchDescription([marker_size_arg, vehicle_topic_arg, realsense, aruco_pnp])
