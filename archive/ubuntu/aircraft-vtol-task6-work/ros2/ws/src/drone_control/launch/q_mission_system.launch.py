from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulation_clock = LaunchConfiguration("sysid_simulation_clock")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sysid_simulation_clock", default_value="true",
                description="Use Gazebo time for SYSID phases; set false for hardware.",
            ),
            DeclareLaunchArgument(
                "sysid_status_timeout_s", default_value=PythonExpression([
                    "'5.0' if '", simulation_clock, "'.lower() == 'true' else '1.5'"
                ]),
                description="Maximum VehicleStatus reception age in OS seconds.",
            ),
            DeclareLaunchArgument(
                "one_yolo_marker_timeout_s", default_value=PythonExpression([
                    "'2.5' if '", simulation_clock, "'.lower() == 'true' else '0.7'"
                ]),
                description="ONE YOLO marker reception timeout: CPU SITL or hardware.",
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
            # 2. YOLO 검출
            # /vtol/camera -> /vision/yolo_bbox
            # ==================================================
            Node(
                package="drone_vision",
                executable="yolo_detector",
                name="yolo_detector",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "image_topic": "/vtol/camera",
                        "model_path": (
                            "/workspace/ros2/ws/src/"
                            "drone_vision/models/aruco_best.pt"
                        ),
                        "confidence_threshold": 0.5,
                        "target_class_id": 0,
                        "secondary_target_class_id": 1,
                        "secondary_bbox_topic": "/two_yolo/large_bbox",
                    }
                ],
            ),

            # ==================================================
            # 3. YOLO bbox + depth로 카메라 XYZ 계산
            #
            # /vision/yolo_bbox
            # /vtol/depth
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
                        "depth_topic": "/vtol/depth",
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
            # /fmu/out/vehicle_local_position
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

            # Large marker (YOLO class 1 / ArUco id 45) depth and NED path.
            Node(
                package="drone_vision",
                executable="target_depth_estimator",
                name="large_target_depth_estimator",
                output="screen",
                emulate_tty=True,
                parameters=[{
                    "bbox_topic": "/two_yolo/large_bbox",
                    "depth_topic": "/vtol/depth",
                    "output_topic": "/two_yolo/large_camera_xyz",
                    "horizontal_fov": 1.3962634,
                    "patch_radius": 3,
                }],
            ),
            Node(
                package="drone_vision",
                executable="target_camera_to_ned",
                name="large_target_camera_to_ned",
                output="screen",
                emulate_tty=True,
                parameters=[{
                    "camera_point_topic": "/two_yolo/large_camera_xyz",
                    "output_topic": "/two_yolo/large_target_ned",
                }],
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
                executable="q_two_yolo_test",
                name="two_yolo_test",
                output="screen",
                emulate_tty=True,
            ),

            Node(
                package="drone_control",
                executable="q_one_yolo",
                name="one_yolo",
                output="screen",
                emulate_tty=True,
                parameters=[{
                    "vehicle_status_timeout_s": ParameterValue(
                        LaunchConfiguration("sysid_status_timeout_s"), value_type=float),
                    "marker_timeout_s": ParameterValue(
                        LaunchConfiguration("one_yolo_marker_timeout_s"), value_type=float),
                }],
            ),

            Node(
                package="drone_control",
                executable="q_generator_trakcing_half",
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
            ),

            Node(
                package="drone_control",
                executable="q_vtol_dashboard",
                name="vtol_dashboard",
                output="screen",
                emulate_tty=True,
            ),

        ]
    )
