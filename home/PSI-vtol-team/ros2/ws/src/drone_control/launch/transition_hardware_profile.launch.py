"""Launch one hardware mission, its current safety monitor and setpoint mux."""
import json
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from datetime import datetime, timedelta, timezone
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap

# Recorded when a profile sets "record": true. PX4 v1.17 names (_v1) are used directly:
# SetRemap does not apply to ExecuteProcess.
BAG_ROOT = Path('/workspace/ros2/flight_bags')
RECORD_TOPICS = [
    '/fmu/out/vehicle_local_position_v1', '/fmu/out/vehicle_attitude', '/fmu/out/vehicle_status_v1',
    '/fmu/out/vehicle_land_detected', '/fmu/out/vehicle_control_mode', '/fmu/out/failsafe_flags',
    '/fmu/out/airspeed_validated_v1', '/fmu/out/wind', '/fmu/out/debug_array',
    '/fmu/out/battery_status_v1', '/fmu/out/vehicle_gps_position', '/fmu/out/vtol_vehicle_status',
    '/fmu/out/vehicle_command_ack', '/fmu/in/trajectory_setpoint', '/fmu/in/offboard_control_mode',
    '/fmu/in/vehicle_command', '/generator_tracking/trajectory_setpoint', '/mission4/status',
    '/mission/state', '/setpoint_mux/source', '/safety/ready', '/safety_monitor/status',
    '/mission/abort', '/mission/emergency', '/mission/integrated_start',
    # Transition missions (5, SJ1, ...): mission phase, DTC approval/debug, PX4 DTC input.
    '/mission_test_tr/status', '/safety/transition_status', '/safety/transition_debug',
    '/generator_tracking/transition_plan', '/fmu/in/vtol_transition_safety',
]


def create_nodes(context):
    config = Path(get_package_share_directory('drone_control')) / 'config'
    mission = LaunchConfiguration('mission').perform(context)
    profiles = json.loads((config/'transition_hardware_profiles.json').read_text())
    if mission not in profiles:
        raise ValueError('Unknown hardware mission: ' + mission)
    profile = profiles[mission]
    model_path = config/profile['model']
    model = json.loads(model_path.read_text())
    # Per-mission safety overrides. Mission 4 stays in MC mode and needs no DTC firmware.
    safety_overrides = {'require_dtc_safety': True, 'enable_rotor_supported_fw': True}
    safety_overrides.update(profile.get('safety', {}))
    safety_yaml = yaml.safe_load((config/'transition_hardware_safety.yaml').read_text())
    safety_yaml = safety_yaml['safety']['ros__parameters']
    info = '미션 ' + mission + ' / 기체 모델 ' + str(model['airframe_id'])
    if not safety_overrides['require_dtc_safety']:
        info += ' / DTC 미사용: 천이 없는 MC 미션'
    elif not model.get('validated', False):
        info += ' / validated=false: 기존 DTC 실기체 검증 조건에 따라 시작이 차단됩니다'
    nodes = [
        SetParameter(name='use_sim_time', value=False),
        SetRemap(src='/fmu/out/arming_check_request', dst='/fmu/out/arming_check_request_v1'),
        SetRemap(src='/fmu/out/battery_status', dst='/fmu/out/battery_status_v1'),
        SetRemap(src='/fmu/out/vehicle_local_position', dst='/fmu/out/vehicle_local_position_v1'),
        SetRemap(src='/fmu/out/vehicle_status', dst='/fmu/out/vehicle_status_v1'),
        SetRemap(src='/fmu/out/airspeed_validated', dst='/fmu/out/airspeed_validated_v1'),
        SetRemap(src='/fmu/out/home_position', dst='/fmu/out/home_position_v1'),
        SetRemap(src='/fmu/in/arming_check_reply', dst='/fmu/in/arming_check_reply_v1'),
        SetRemap(src='/fmu/in/vehicle_attitude_setpoint', dst='/fmu/in/vehicle_attitude_setpoint_v1'),

        LogInfo(msg=info),
        # One merged dict: the yaml scopes its values under "safety:", and ROS 2 applies
        # node-scoped yaml after launch dicts ("/**"), so a separate dict cannot override it.
        Node(package='drone_control', executable='safety', name='safety',
             output='screen', parameters=[{
                 **safety_yaml,
                 'simulation_mode': False, 'use_sim_time': False,
                 **safety_overrides,
                 'allow_relaxed_simulation_limits': False,
                 'dtc_model_file': str(model_path)}]),
        Node(package='drone_control', executable='setpoint_mux', name='setpoint_mux',
             output='screen', parameters=[{'use_sim_time': False}]),
        Node(package='drone_control', executable=profile['executable'],
             name=('generator_tracking' if mission == '6' else
                   'mission4_mc_pusher' if mission == '4' else 'mission_test_tr'),
             output='screen', parameters=[profile['parameters']],
             remappings=[('/mission/start', '/mission/integrated_start')]),
    ]
    if profile.get('record', False):
        # Flight recording for on-site analysis (ros2 run drone_control flight_report).
        # Separate process: if it fails, the mission is unaffected. Stops on the launch SIGINT.
        stamp = datetime.now(timezone(timedelta(hours=9))).strftime('%Y%m%d_%H%M%S')
        BAG_ROOT.mkdir(parents=True, exist_ok=True)
        bag = str(BAG_ROOT / ('m' + mission.replace(' ', '_') + '_' + stamp))
        nodes.append(LogInfo(msg='비행 기록: ' + bag))
        nodes.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag] + RECORD_TOPICS,
                                    output='log', sigterm_timeout='10', sigkill_timeout='5'))
    if mission=='6':
        nodes.append(Node(package='drone_control', executable='task6_supervisor',
                          name='mission_manager', output='screen',
                          parameters=[{'use_sim_time': False}],
                          remappings=[('/mission/start', '/mission/integrated_start')]))
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='4'),
        OpaqueFunction(function=create_nodes)])
