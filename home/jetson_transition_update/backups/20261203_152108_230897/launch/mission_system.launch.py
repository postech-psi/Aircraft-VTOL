from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    marker_size_m = LaunchConfiguration("marker_size_m")
    common_env = {
        "PYTHONOPTIMIZE": "1",
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            "marker_size_m",
            default_value="0.18",
            description="Measured black outer marker square side in meters; required for valid PnP depth.",
        ),
        Node(
            package="drone_control",
            executable="setpoint_mux",
            name="setpoint_mux",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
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
        ),

        Node(
            package="drone_control",
            executable="vertiport_tracking",
            name="vertiport_tracking",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
        ),
    
        Node(
            package="drone_vision",
            executable="aruco23_pnp_ned",
            name="aruco23_pnp_ned",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            parameters=[
                {
                    "image_topic": "/camera/camera/color/image_raw",
                    "camera_info_topic": "/camera/camera/color/camera_info",
                    "local_position_topic": "/fmu/out/vehicle_local_position_v1",
                    "attitude_topic": "/fmu/out/vehicle_attitude",
                    "target_ned_topic": "/target/ned",
                    "marker_size_m": ParameterValue(marker_size_m, value_type=float),
                    "camera_offset_forward_m": 0.35,
                    "camera_offset_right_m": 0.0,
                    "camera_offset_down_m": 0.08,
                    "camera_to_body_rotation": [
                        -1.0, 0.0, 0.0,
                        0.0, -1.0, 0.0,
                        0.0, 0.0, 1.0,
                    ],
                }
            ],
        ),

        Node(
            package="drone_dashboard",
            executable="drone_dashboard",
            name="drone_dashboard_real",
            arguments=["--mode", "real"],
            output="screen",
            emulate_tty=True,
        ),

 
    ])
    
