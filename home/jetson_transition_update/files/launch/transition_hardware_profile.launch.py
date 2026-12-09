"""Launch one hardware mission, its current safety monitor and setpoint mux."""
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

def create_nodes(context):
    config = Path(get_package_share_directory('drone_control')) / 'config'
    mission = LaunchConfiguration('mission').perform(context)
    profiles = json.loads((config/'transition_hardware_profiles.json').read_text())
    if mission not in profiles:
        raise ValueError('Unknown hardware mission: ' + mission)
    profile = profiles[mission]
    model_path = config/profile['model']
    model = json.loads(model_path.read_text())
    info = '기체 모델 ' + str(model['airframe_id'])
    if not model.get('validated', False):
        info += ' / validated=false: 기존 DTC 실기체 검증 조건에 따라 시작이 차단됩니다'
    nodes = [
        SetParameter(name='use_sim_time', value=False),
        LogInfo(msg=info),
        Node(package='drone_control', executable='safety', name='safety',
             output='screen', parameters=[str(config/'transition_hardware_safety.yaml'), {
                 'simulation_mode': False, 'use_sim_time': False,
                 'enable_rotor_supported_fw': True, 'require_dtc_safety': True,
                 'allow_relaxed_simulation_limits': False,
                 'dtc_model_file': str(model_path)}]),
        Node(package='drone_control', executable='setpoint_mux', name='setpoint_mux',
             output='screen', parameters=[{'use_sim_time': False}]),
        Node(package='drone_control', executable=profile['executable'],
             name='generator_tracking' if mission=='6' else 'mission_test_tr',
             output='screen', parameters=[profile['parameters']],
             remappings=[('/mission/start', '/mission/integrated_start')]),
    ]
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
