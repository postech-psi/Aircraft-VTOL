from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("drone_dashboard")
    vehicle_config = PathJoinSubstitution([package_share, "config", "vehicle.yaml"])
    dashboard_config = PathJoinSubstitution([package_share, "config", "dashboard.yaml"])
    warnings_config = PathJoinSubstitution([package_share, "config", "warnings.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_realsense",
                default_value="true",
                description="Start the Intel RealSense ROS2 wrapper for the D465",
            ),
            DeclareLaunchArgument("camera_name", default_value="camera"),
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "launch",
                    "realsense2_camera",
                    "rs_launch.py",
                    ["camera_name:=", LaunchConfiguration("camera_name")],
                    "enable_color:=true",
                    "enable_depth:=true",
                    "align_depth.enable:=true",
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_realsense")),
            ),
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard_real",
                output="screen",
                arguments=[
                    "--mode",
                    "real",
                    "--real-adapter",
                    "ros2_px4",
                    "--vehicle-config",
                    vehicle_config,
                    "--dashboard-config",
                    dashboard_config,
                    "--warnings-config",
                    warnings_config,
                ],
            ),
        ]
    )
