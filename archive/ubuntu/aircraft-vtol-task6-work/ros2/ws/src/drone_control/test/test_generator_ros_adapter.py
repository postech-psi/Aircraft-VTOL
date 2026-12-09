"""Exercise real callbacks/mux code with transport-only ROS test doubles."""
import importlib
import math
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np


class Message:
    def __init__(self, **values):
        self.__dict__.update(values)


class VehicleStatus(Message):
    ARMING_STATE_ARMED = 2
    VEHICLE_TYPE_ROTARY_WING = 1
    VEHICLE_TYPE_FIXED_WING = 2
    NAVIGATION_STATE_OFFBOARD = 14
    NAVIGATION_STATE_AUTO_LAND = 18


class VehicleCommand(Message):
    VEHICLE_CMD_DO_VTOL_TRANSITION = 3000
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class Node:
    def __init__(self, name):
        self.name = name
        self.parameters = {'use_sim_time': False}
        self.publishers = {}

    def declare_parameter(self, name, value):
        self.parameters[name] = value

    def get_parameter(self, name):
        return Message(value=self.parameters[name])

    def create_publisher(self, _type, topic, _qos):
        publisher = Publisher()
        self.publishers[topic] = publisher
        return publisher

    def create_subscription(self, *_args):
        return Message()

    def create_timer(self, *_args, **_kwargs):
        return Message()

    def get_logger(self):
        return Message(info=lambda _s: None, warn=lambda _s: None)

    def get_clock(self):
        return Message(now=lambda: Message(nanoseconds=100_000_000_000))


def install_transport_doubles():
    modules = {}
    for name in ('rclpy', 'rclpy.node', 'rclpy.clock', 'rclpy.qos', 'std_msgs', 'std_msgs.msg', 'px4_msgs', 'px4_msgs.msg'):
        modules[name] = types.ModuleType(name)
    modules['ament_index_python'] = types.ModuleType('ament_index_python')
    modules['ament_index_python.packages'] = types.ModuleType('ament_index_python.packages')
    modules['ament_index_python.packages'].get_package_share_directory = lambda _n: '/missing-test-model'
    modules['rclpy.node'].Node = Node
    modules['rclpy.clock'].Clock = Message
    modules['rclpy.clock'].ClockType = Message(STEADY_TIME=1)
    modules['std_msgs.msg'].String = Message
    for name in ('AirspeedValidated', 'TrajectorySetpoint', 'VehicleAttitude', 'VehicleCommandAck',
                 'VehicleLocalPosition', 'OffboardControlMode', 'DebugArray'):
        setattr(modules['px4_msgs.msg'], name, Message)
    modules['px4_msgs.msg'].VehicleStatus = VehicleStatus
    modules['px4_msgs.msg'].VehicleCommand = VehicleCommand
    modules['rclpy.qos'].QoSProfile = lambda **kw: Message(**kw)
    for alias in ('ReliabilityPolicy', 'QoSReliabilityPolicy'):
        setattr(modules['rclpy.qos'], alias, Message(BEST_EFFORT=1))
    for alias in ('DurabilityPolicy', 'QoSDurabilityPolicy'):
        setattr(modules['rclpy.qos'], alias, Message(VOLATILE=1, TRANSIENT_LOCAL=2))
    for alias in ('HistoryPolicy', 'QoSHistoryPolicy'):
        setattr(modules['rclpy.qos'], alias, Message(KEEP_LAST=1))
    return modules


def local(timestamp=1, **updates):
    values = dict(timestamp=timestamp, x=0., y=0., z=-30., vx=0., vy=0., vz=0., heading=0.,
                  xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True,
                  xy_reset_counter=0, z_reset_counter=0, heading_reset_counter=0, ref_timestamp=1)
    values.update(updates)
    return Message(**values)


def status(timestamp=1, **updates):
    values = dict(timestamp=timestamp, vehicle_type=1, in_transition_mode=False,
                  in_transition_to_fw=False, arming_state=2, nav_state=14, failsafe=False)
    values.update(updates)
    return VehicleStatus(**values)


class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module_patch = patch.dict(sys.modules, install_transport_doubles())
        cls.module_patch.start()
        cls.generator = importlib.import_module('drone_control.generator_tracking')
        cls.mux_module = importlib.import_module('drone_control.setpoint_mux')

    @classmethod
    def tearDownClass(cls):
        sys.modules.pop('drone_control.generator_tracking', None)
        sys.modules.pop('drone_control.setpoint_mux', None)
        cls.module_patch.stop()

    def setUp(self):
        self.now = 100.0
        self.clock = patch('time.monotonic', side_effect=lambda: self.now)
        self.clock.start()
        self.node = self.generator.VTOLMissionManager()
        self.node.require_dtc_safety = False  # existing adapter behavior isolated from the new interlock
        self.mux = self.mux_module.SetpointMux()
        self.mux.local_position_callback(local())
        self.mux.vehicle_status_callback(status())
        self.mux.source_callback(Message(data='HOLD'))

    def tearDown(self):
        self.clock.stop()

    def prepare_simulated_takeoff(self):
        self.sim_now = 10.0
        self.node.parameters['use_sim_time'] = True
        self.node.get_clock = lambda: Message(now=lambda: Message(
            nanoseconds=round(self.sim_now * 1e9)))
        cfg = self.generator.MissionConfig(surfaceless_firmware_confirmed=True,
            min_airspeed_mps=10., max_airspeed_mps=20., transition_corridor_length_m=80.,
            geofence_radius_m=1000.)
        self.node.config = cfg
        self.node.controller = self.generator.MissionController(cfg)
        c = self.node.controller
        c.origin = np.zeros(3)
        c.state = self.generator._ControlState.TAKEOFF_MC
        c.started_at = c.mission_at = c.last_tick = self.sim_now
        c.mission = 'GENERATOR_OUTBOUND'
        self.node._last_control_wall = self.now

    def sim_step(self, sample, wall_dt=.05, sim_dt=.0125):
        self.now += wall_dt
        self.sim_now += sim_dt
        self.node.local_position_callback(local(timestamp=sample, z=0.))
        self.node.vehicle_status_callback(status(timestamp=sample))
        self.node.attitude_callback(Message(timestamp=sample, q=[1, 0, 0, 0]))
        self.node.airspeed_callback(Message(timestamp=sample, calibrated_airspeed_m_s=0.,
            airspeed_sensor_measurement_valid=True, selected_airspeed_index=1))
        self.node.mission_state_callback(Message(data='GENERATOR_OUTBOUND'))
        self.node.timer_callback()

    def test_slow_simulation_uses_sim_time_without_false_timing_gap(self):
        self.prepare_simulated_takeoff()
        for sample in range(1, 81):
            self.sim_step(sample)
        self.assertEqual(self.node.controller.state, self.generator._ControlState.TAKEOFF_MC)
        self.assertAlmostEqual(self.node.controller.last_tick, 11.)
        self.assertAlmostEqual(self.node.telemetry.local_at, self.sim_now)
        self.assertNotEqual(self.node.telemetry.local_at, self.now)

    def test_real_executor_stall_still_aborts_with_sim_clock(self):
        self.prepare_simulated_takeoff()
        self.sim_step(1)
        self.sim_step(2, wall_dt=.6, sim_dt=.01)
        self.assertEqual(self.node.controller.failure, 'CONTROL_TIMING_GAP')
        self.assertEqual(self.node.controller.state, self.generator._ControlState.ABORT_TO_MC)
        for sample in range(3, 33):
            self.sim_step(sample, sim_dt=.05)
        self.assertTrue(self.node.abort_pub.messages)

    def test_repeated_sim_clock_does_not_create_zero_dt_failure(self):
        self.prepare_simulated_takeoff()
        self.sim_step(1, sim_dt=0.)
        self.assertEqual(self.node.controller.state, self.generator._ControlState.TAKEOFF_MC)
        self.assertFalse(self.node.abort_pub.messages)
        self.sim_step(2)
        self.assertEqual(self.node.controller.state, self.generator._ControlState.TAKEOFF_MC)

    def test_sim_clock_backward_jump_still_aborts(self):
        self.prepare_simulated_takeoff()
        self.sim_step(1)
        self.sim_step(2, sim_dt=-1.)
        self.assertEqual(self.node.controller.failure, 'CONTROL_TIMING_GAP')

    def test_only_mux_publishes_px4_heartbeat(self):
        self.assertNotIn('/fmu/in/offboard_control_mode', self.node.publishers)
        self.assertNotIn('/fmu/in/trajectory_setpoint', self.node.publishers)
        self.assertIn('/fmu/in/offboard_control_mode', self.mux.publishers)

    def test_original_generator_function_and_state_names_are_available(self):
        functions = ('load_waypoints_and_paths', 'local_position_callback',
                     'vehicle_status_callback', 'mission_state_callback', 'now_us',
                     'publish_offboard_mode_position', 'publish_position_setpoint',
                     'publish_vehicle_command', 'publish_status', 'arm', 'set_offboard_mode',
                     'transition_to_fw', 'transition_to_mc', 'change_state', 'timer_callback',
                     'handle_wait_offboard', 'handle_takeoff_mc_at_wp1',
                     'handle_transition_to_fw_to_wp2', 'handle_follow_fw_generated_path',
                     'handle_transition_to_mc_wp5_to_rep', 'handle_follow_mc_path_to_rep',
                     'handle_transition_to_fw_rep_to_wp5_return',
                     'handle_follow_fw_generated_path_return',
                     'handle_transition_to_mc_wp2_to_wp1_return',
                     'handle_follow_mc_path_to_wp1', 'handle_mission_done')
        for name in functions:
            self.assertTrue(callable(getattr(self.node, name)), name)
        for name in ('WAIT_OFFBOARD', 'TAKEOFF_MC_AT_WP1', 'TRANSITION_TO_FW_TO_WP2',
                     'FOLLOW_FW_GENERATED_PATH', 'TRANSITION_TO_MC_WP5_TO_REP',
                     'FOLLOW_MC_PATH_TO_REP', 'TRANSITION_TO_FW_REP_TO_WP5_RETURN',
                     'FOLLOW_FW_GENERATED_PATH_RETURN', 'TRANSITION_TO_MC_WP2_TO_WP1_RETURN',
                     'FOLLOW_MC_PATH_TO_WP1', 'MISSION_DONE'):
            self.assertTrue(hasattr(self.generator.MissionState, name), name)

    def test_original_command_functions_publish_the_correct_px4_commands(self):
        for function, code, p1, p2 in (
                (self.node.arm, 400, 1., 0.),
                (self.node.set_offboard_mode, 176, 1., 6.),
                (self.node.transition_to_fw, 3000, 4., 0.),
                (self.node.transition_to_mc, 3000, 3., 0.)):
            function()
            message = self.node.vehicle_command_pub.messages[-1]
            self.assertEqual((message.command, message.param1, message.param2), (code, p1, p2))

    def test_timer_dispatches_original_outbound_and_return_handlers(self):
        self.node.controller.state = self.generator._ControlState.TRANSITION_FW
        for returning, name, state_name in (
                (False, 'handle_transition_to_fw_to_wp2', 'TRANSITION_TO_FW_TO_WP2'),
                (True, 'handle_transition_to_fw_rep_to_wp5_return', 'TRANSITION_TO_FW_REP_TO_WP5_RETURN')):
            self.node.controller.returning = returning
            self.assertEqual(self.node.state.name, state_name)
            with patch.object(self.node, name) as handler:
                self.node.timer_callback()
                handler.assert_called_once_with()

    def test_original_waypoint_names_are_available_on_generator_node(self):
        self.assertIsNone(self.node.wp1)
        self.node.controller.origin = np.array([20.0, -10.0, 3.0])
        expected = {'wp1': [20, -2, -27], 'wp2': [70, -10, -27],
                    'wp3': [120, 30, -27], 'wp4': [170, 30, -27],
                    'wp5': [120, -10, -27], 'rep': [30, 20, -2]}
        for name, position in expected.items():
            np.testing.assert_array_equal(getattr(self.node, name), position)
        changed = self.node.wp2
        changed[:] = 0
        np.testing.assert_array_equal(self.node.wp2, expected['wp2'])

    def test_default_adapter_never_arms(self):
        self.node.local_position_callback(local())
        self.node.vehicle_status_callback(status())
        self.node.attitude_callback(Message(timestamp=1, q=[1, 0, 0, 0]))
        self.node.mission_state_callback(Message(data='GENERATOR_OUTBOUND'))
        for _ in range(80):
            self.now += 0.05
            self.node.mission_state_callback(Message(data='GENERATOR_OUTBOUND'))
            self.node.timer_callback()
        self.assertFalse(self.node.vehicle_command_pub.messages)

    def test_duplicate_telemetry_does_not_refresh_watchdog(self):
        self.node.local_position_callback(local())
        original = self.node.telemetry.local_at
        self.now += 0.4
        self.node.local_position_callback(local())
        self.assertEqual(self.node.telemetry.local_at, original)

    def test_invalid_local_flags_are_respected(self):
        self.node.local_position_callback(local(xy_valid=False))
        self.assertFalse(self.node.telemetry.local_valid)

    def test_invalid_attitude_quaternion_is_rejected(self):
        self.node.attitude_callback(Message(timestamp=1, q=[0, 0, 0, 0]))
        self.assertTrue(math.isnan(self.node.telemetry.yaw))

    def test_quaternion_yaw_is_decoded(self):
        self.node.attitude_callback(Message(timestamp=1, q=[math.sqrt(.5), 0, 0, math.sqrt(.5)]))
        self.assertAlmostEqual(self.node.telemetry.yaw, math.pi / 2)

    def test_ground_minus_wind_is_not_accepted_as_pitot(self):
        self.node.airspeed_callback(Message(timestamp=1, calibrated_airspeed_m_s=12.,
                                            airspeed_sensor_measurement_valid=False, selected_airspeed_index=0))
        self.assertFalse(self.node.telemetry.airspeed_valid)

    def test_mc_hold_latches_entry_position(self):
        self.mux.control_loop()
        first = self.mux.traj_pub.messages[-1].position
        self.mux.local_position_callback(local(timestamp=2, x=1, y=1))
        self.mux.control_loop()
        self.assertEqual(self.mux.traj_pub.messages[-1].position, first)

    def test_fw_fallback_cannot_publish_hover_goal(self):
        self.mux.vehicle_status_callback(status(timestamp=2, vehicle_type=2))
        self.mux.source_callback(Message(data='GENERATOR'))
        self.mux.control_loop()
        self.assertFalse(self.mux.traj_pub.messages)
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_stale_pose_suppresses_mux_heartbeat(self):
        self.now += 0.6
        self.mux.source_callback(Message(data='HOLD'))
        self.mux.control_loop()
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_status_uses_a_separate_watchdog_for_normal_two_hertz_rate(self):
        self.now += .6
        self.mux.local_position_callback(local(timestamp=2))
        self.mux.source_callback(Message(data='HOLD'))
        self.mux.control_loop()
        self.assertEqual(len(self.mux.offboard_pub.messages), 1)
        self.now += 1.0
        self.mux.local_position_callback(local(timestamp=3))
        self.mux.source_callback(Message(data='HOLD'))
        self.mux.control_loop()
        self.assertEqual(len(self.mux.offboard_pub.messages), 1)

    def test_lost_mission_source_suppresses_mux_heartbeat(self):
        self.now += 0.6
        self.mux.local_position_callback(local(timestamp=2))
        self.mux.vehicle_status_callback(status(timestamp=2))
        self.mux.control_loop()
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_nan_only_setpoint_is_not_forwarded(self):
        self.mux.source_callback(Message(data='GENERATOR'))
        self.mux.generator_sp_callback(Message(timestamp=1, position=[math.nan]*3,
                                               velocity=[math.nan]*3, acceleration=[math.nan]*3,
                                               yaw=math.nan, yawspeed=math.nan))
        self.mux.control_loop()
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_duplicate_producer_setpoint_does_not_refresh_watchdog(self):
        msg = Message(timestamp=1)
        self.mux.generator_sp_callback(msg)
        self.now += .4
        self.mux.generator_sp_callback(msg)
        self.assertEqual(self.mux.last_generator_sp_time, 100.)

    def test_vertiport_is_blocked_until_mc(self):
        self.mux.vehicle_status_callback(status(timestamp=2, vehicle_type=2))
        self.mux.source_callback(Message(data='VERTIPORT'))
        self.mux.control_loop()
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_px4_failsafe_stops_mux_output(self):
        self.mux.vehicle_status_callback(status(timestamp=2, failsafe=True))
        self.mux.control_loop()
        self.assertFalse(self.mux.offboard_pub.messages)

    def test_px4_auto_land_stops_mux_output(self):
        self.mux.control_loop()
        self.assertEqual(len(self.mux.traj_pub.messages), 1)
        self.mux.vehicle_status_callback(status(
            timestamp=2, nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LAND))
        self.mux.control_loop()
        self.assertEqual(len(self.mux.traj_pub.messages), 1)
        self.assertEqual(len(self.mux.offboard_pub.messages), 1)

    def test_frame_reset_discards_old_targets(self):
        self.mux.generator_sp_callback(Message(timestamp=1))
        self.mux.local_position_callback(local(timestamp=2, xy_reset_counter=1))
        self.assertIsNone(self.mux.generator_sp)


if __name__ == '__main__':
    unittest.main()
