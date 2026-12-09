from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _optional_bringup(context):
    enabled = LaunchConfiguration("start_bringup").perform(context).lower() in ("1", "true", "yes", "on")
    if not enabled:
        return []
    bringup_launch = LaunchConfiguration("bringup_launch").perform(context)
    if not bringup_launch:
        package = LaunchConfiguration("bringup_package").perform(context)
        launch_file = LaunchConfiguration("bringup_launch_file").perform(context)
        bringup_launch = str(Path(get_package_share_directory(package)) / "launch" / launch_file)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup_launch))]


def generate_launch_description():
    pkg_share = FindPackageShare("drone_dashboard")
    vehicle_config = PathJoinSubstitution([pkg_share, "config", "vehicle.yaml"])
    dashboard_config = PathJoinSubstitution([pkg_share, "config", "dashboard.yaml"])
    warnings_config = PathJoinSubstitution([pkg_share, "config", "warnings.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="sim", description="sim, real, mavlink, replay, or demo"),
            DeclareLaunchArgument("real_adapter", default_value="ros2_px4", description="ros2_px4 or mavlink"),
            DeclareLaunchArgument(
                "start_bringup",
                default_value="false",
                description="Include the selected drone_bringup launch file",
            ),
            DeclareLaunchArgument("bringup_package", default_value="drone_bringup"),
            DeclareLaunchArgument("bringup_launch_file", default_value="full_system.launch.py"),
            DeclareLaunchArgument(
                "bringup_launch",
                default_value="",
                description="Optional absolute launch path; overrides bringup_package and bringup_launch_file",
            ),
            OpaqueFunction(function=_optional_bringup),
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard",
                output="screen",
                arguments=[
                    "--mode",
                    LaunchConfiguration("mode"),
                    "--real-adapter",
                    LaunchConfiguration("real_adapter"),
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
