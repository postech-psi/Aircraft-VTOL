"""Unified q entry point. Exactly one mux per invocation; no mission autostart."""
import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _value(context, name):
    return LaunchConfiguration(name).perform(context)


def _number(context, name, default):
    raw=_value(context,name)
    value=default if raw=='auto' else float(raw)
    if not math.isfinite(value) or value<=0.:
        raise ValueError(f'{name} must be finite and positive')
    return value


def _node(executable, name=None, package='drone_control', parameters=None, **kwargs):
    result=dict(package=package,executable=executable,name=name or executable,
                output='screen',emulate_tty=True)
    if parameters is not None: result['parameters']=parameters
    result.update(kwargs)
    return Node(**result)


def _vision_nodes(context, single_marker):
    confidence=float(_value(context,'confidence_threshold'))
    if not math.isfinite(confidence) or not 0.<confidence<=1.:
        raise ValueError('confidence_threshold must be in (0,1]')
    depth=_value(context,'depth_topic')
    nodes=[
        _node('yolo_detector',package='drone_vision',additional_env={
            'OMP_NUM_THREADS':'2','OMP_THREAD_LIMIT':'2','MKL_NUM_THREADS':'2','OPENBLAS_NUM_THREADS':'1'},
            parameters=[{
                'image_topic':_value(context,'image_topic'),
                'model_path':_value(context,'model_path'),
                'confidence_threshold':confidence,'target_class_id':0,
                'secondary_target_class_id':-1 if single_marker else 1,
                'bbox_topic':'/vision/yolo_bbox',
                'secondary_bbox_topic':'/two_yolo/large_bbox',
            }]),
        _node('target_depth_estimator',package='drone_vision',parameters=[{
            'bbox_topic':'/vision/yolo_bbox','depth_topic':depth,
            'output_topic':'/vision/target_camera_xyz','horizontal_fov':1.3962634,'patch_radius':3}]),
        _node('target_camera_to_ned',package='drone_vision',parameters=[{
            'camera_point_topic':'/vision/target_camera_xyz','output_topic':'/target/ned'}]),
    ]
    if not single_marker:
        nodes.extend([
            _node('target_depth_estimator',name='large_target_depth_estimator',package='drone_vision',
                  parameters=[{'bbox_topic':'/two_yolo/large_bbox','depth_topic':depth,
                      'output_topic':'/two_yolo/large_camera_xyz','horizontal_fov':1.3962634,'patch_radius':3}]),
            _node('target_camera_to_ned',name='large_target_camera_to_ned',package='drone_vision',
                  parameters=[{'camera_point_topic':'/two_yolo/large_camera_xyz',
                      'output_topic':'/two_yolo/large_target_ned'}]),
        ])
    return nodes


def _sysid_node(context, simulation):
    profile=_value(context,'params_file')
    if not profile:
        filename='sysid_quad_sim.yaml' if simulation else 'sysid_quad.yaml'
        profile=os.path.join(get_package_share_directory('drone_control'),'config',filename)
    if not os.path.isfile(profile):
        raise ValueError(f'SYSID params_file does not exist: {profile}')
    overrides={}
    mode=_value(context,'experiment_mode')
    if mode!='auto': overrides['mode']=mode
    cells=_value(context,'battery_cells')
    if cells!='auto':
        value=int(cells)
        if not 1<=value<=16: raise ValueError('battery_cells must be in [1,16]')
        overrides['battery_cell_count']=value
    if _value(context,'status_timeout_s')!='auto':
        overrides['status_timeout_s']=_number(context,'status_timeout_s',5. if simulation else 1.5)
    return _node('q_system_identification',parameters=[profile,overrides])


def _create_nodes(context):
    task=_value(context,'task')
    simulation=_value(context,'simulation')=='true'
    status=_number(context,'status_timeout_s',5. if simulation else 1.5)
    marker=_number(context,'marker_timeout_s',2.5 if simulation else .7)
    nodes=[_node('q_setpoint_mux',name='setpoint_mux')]
    if simulation and task in ('sysid','mission'):
        nodes.append(_node('parameter_bridge',name='sysid_clock_bridge',package='ros_gz_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']))
    if task=='sysid':
        nodes.append(_sysid_node(context,simulation))
        return nodes

    nodes.append(_node('q_supervision',name='mission_manager'))
    if task=='one_yolo':
        confidence=float(_value(context,'confidence_threshold'))
        nodes.extend([
            _node('q_safety',name='safety',parameters=[{
                'vehicle_status_timeout_s':status,'land_status_timeout_s':status}]),
            _node('q_one_yolo',name='one_yolo',parameters=[{
                'vehicle_status_timeout_s':status,'marker_timeout_s':marker,
                'minimum_confidence':confidence}]),
        ])
        nodes.extend(_vision_nodes(context,True))
        return nodes

    if task!='mission': raise ValueError('task must be sysid, one_yolo or mission')
    for executable,name in (
        ('q_generator_tracking','generator_tracking'),('q_vertiport_tracking','vertiport_tracking'),
        ('q_wp1_test','wp1_test'),('q_safety','safety'),('q_wp2_stop','wp2_stop'),
        ('q_wp3_test','wp3_test'),('q_wp2_test','wp2_test'),('q_two_yolo_test','two_yolo_test'),
        ('q_generator_trakcing_half','generator_tracking_half'),
        ('q_generator_tracking_new_half','generator_tracking_new_half')):
        nodes.append(_node(executable,name=name))
    nodes.append(_node('q_one_yolo',name='one_yolo',parameters=[{
        'vehicle_status_timeout_s':status,'marker_timeout_s':marker}]))
    nodes.extend(_vision_nodes(context,False))
    nodes.append(_sysid_node(context,simulation))
    nodes.append(_node('q_vtol_dashboard',name='vtol_dashboard'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task',default_value='mission',choices=['sysid','one_yolo','mission'],
                              description='SYSID only, single-marker landing, or the full mission stack.'),
        DeclareLaunchArgument('simulation',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('experiment_mode',default_value='SI_1',choices=['SI_0A','SI_1','auto'],
                              description='auto keeps the mode in a custom SYSID params file.'),
        DeclareLaunchArgument('battery_cells',default_value='auto',
                              description='auto uses the selected SYSID profile; otherwise specify actual cells.'),
        DeclareLaunchArgument('params_file',default_value='',description='Optional custom SYSID YAML.'),
        DeclareLaunchArgument('status_timeout_s',default_value='auto'),
        DeclareLaunchArgument('marker_timeout_s',default_value='auto'),
        DeclareLaunchArgument('image_topic',default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic',default_value='/camera/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('model_path',default_value='/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt'),
        DeclareLaunchArgument('confidence_threshold',default_value='0.5'),
        OpaqueFunction(function=_create_nodes),
    ])
