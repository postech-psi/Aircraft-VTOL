from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulation_clock = LaunchConfiguration("sysid_simulation_clock")
    marker_size_m = LaunchConfiguration("marker_size_m")
    enable_system_identification = LaunchConfiguration("enable_system_identification")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "marker_size_m", default_value="0.18",
                description="Measured black outer marker square side in meters; required for valid PnP depth.",
            ),
            DeclareLaunchArgument(
                "enable_system_identification", default_value="false",
                description="Enable the SI_1 node that can arm and enter Offboard; opt in explicitly.",
            ),
            DeclareLaunchArgument(
                "sysid_simulation_clock", default_value="false",
                description="Use Gazebo time for SYSID phases; set false for hardware.",
            ),
            DeclareLaunchArgument(
                "sysid_status_timeout_s", default_value=PythonExpression([
                    "'5.0' if '", simulation_clock, "'.lower() == 'true' else '1.5'"
                ]),
                description="Maximum VehicleStatus reception age in OS seconds.",
            ),
            Node(
                package="ros_gz_bridge", executable="parameter_bridge",
                name="sysid_clock_bridge", output="screen",
                arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                condition=IfCondition(simulation_clock),
            ),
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
            # 2. OpenCV ArUco ID23 + known-size PnP -> camera XYZ and target NED
            Node(
                package="drone_vision",
                executable="aruco23_pnp_ned",
                name="aruco23_pnp_ned",
                output="screen",
                emulate_tty=True,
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
                executable="q_one_yolo",
                name="one_yolo",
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

            Node(
                package="drone_control",
                executable="q_system_identification",
                name="q_system_identification",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "mode": "SI_1",
                        "auto_arm_and_offboard": True,
                        "auto_land_after_finish": True,
                        "auto_versioned_topics": False,
                        "use_simulation_clock": ParameterValue(simulation_clock, value_type=bool),
                        "use_height_rate_for_settle": ParameterValue(simulation_clock, value_type=bool),
                        "status_timeout_s": ParameterValue(
                            LaunchConfiguration("sysid_status_timeout_s"), value_type=float),
                        "yaw_setpoint_rad": 0.0,
                    }
                ],
                condition=IfCondition(enable_system_identification),
            ),

            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard_real",
                arguments=["--mode", "real"],
                output="screen",
                emulate_tty=True,
            ),

        ]
    )
