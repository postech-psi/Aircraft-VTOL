"""Flight sequencing regressions using transport doubles; no ROS or vehicle IO."""
import csv
import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


class Message:
    def __init__(self, **values):
        self.__dict__.update(values)


class VehicleStatus(Message):
    ARMING_STATE_ARMED = 2
    NAVIGATION_STATE_OFFBOARD = 14
    NAVIGATION_STATE_MAX = 255


class VehicleCommand(Message):
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    VEHICLE_CMD_NAV_LAND = 21


class Publisher:
    def __init__(self):
        self.messages = []
        self.callback = None

    def publish(self, msg):
        self.messages.append(msg)
        if self.callback is not None:
            self.callback(msg)


class Node:
    overrides = {}

    def __init__(self, name):
        self.name = name
        self.parameters = {}
        self.publishers = {}
        self.subscriptions = {}
        self.test_time = 100.0

    def declare_parameter(self, name, value):
        self.parameters[name] = self.overrides.get(name, value)

    def get_parameter(self, name):
        return Message(value=self.parameters[name])

    def create_publisher(self, _type, topic, _qos):
        pub = Publisher()
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, _type, topic, callback, qos):
        self.subscriptions[topic] = callback
        return Message()

    def create_timer(self, *_args):
        return Message()

    def get_logger(self):
        return Message(**{name: lambda _s: None for name in ('info', 'warn', 'error', 'debug')})

    def get_clock(self):
        return Message(now=lambda: Message(nanoseconds=int(self.test_time * 1e9)))


def transport_doubles():
    names = ('rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg',
             'rosgraph_msgs', 'rosgraph_msgs.msg', 'px4_msgs', 'px4_msgs.msg')
    modules = {name: types.ModuleType(name) for name in names}
    modules['rclpy.node'].Node = Node
    modules['std_msgs.msg'].String = Message
    modules['rosgraph_msgs.msg'].Clock = Message
    for name in ('OffboardControlMode', 'TrajectorySetpoint', 'VehicleLocalPosition', 'VehicleAttitude',
                 'VehicleAttitudeSetpoint', 'VehicleThrustSetpoint',
                 'VehicleTorqueSetpoint', 'VehicleAngularVelocity'):
        setattr(modules['px4_msgs.msg'], name, Message)
    modules['px4_msgs.msg'].VehicleStatus = VehicleStatus
    modules['px4_msgs.msg'].VehicleCommand = VehicleCommand
    modules['rclpy.qos'].QoSProfile = lambda **kw: Message(**kw)
    modules['rclpy.qos'].ReliabilityPolicy = Message(BEST_EFFORT=1)
    modules['rclpy.qos'].DurabilityPolicy = Message(VOLATILE=1, TRANSIENT_LOCAL=2)
    modules['rclpy.qos'].HistoryPolicy = Message(KEEP_LAST=1)
    for name in ('ReliabilityPolicy', 'DurabilityPolicy', 'HistoryPolicy'):
        setattr(modules['rclpy.qos'], 'QoS' + name, getattr(modules['rclpy.qos'], name))
    return modules


def load_source(filename, name):
    directory = Path(__file__).resolve().parents[1] / 'drone_control'
    if not directory.is_dir():
        directory = Path(__file__).resolve().parent  # Local review staging directory.
    spec = importlib.util.spec_from_file_location(name, directory / filename)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {name: module, **transport_doubles()}):
        spec.loader.exec_module(module)
    return module


SYSID = load_source('q_system_identification.py', '_sysid_regression')
SUPERVISION = load_source('q_supervision.py', '_sysid_supervision_regression')
MUX = load_source('q_setpoint_mux.py', '_sysid_mux_regression')


class SysIdTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.node = self.make_node()
        self.fresh()
        self.node.origin = SYSID.Vec3(0., 0., 0.)
        self.node.hover_ref = SYSID.Vec3(0., 0., -3.)
        self.node.current_axis = 'N'
        self.node.mode = SYSID.Mode.POSITIVE
        self.node.phase_start_s = self.node.now_s()

    def make_node(self, **overrides):
        values = dict(mode='SI_1', axes='N', repeats=1, log_directory=self.tmp.name)
        values.update(overrides)
        with patch.object(Node, 'overrides', values):
            node = SYSID.SysIdExperiment()
        self.addCleanup(node.close_log)
        return node

    def fresh(self):
        n = self.node
        lpos = Message(timestamp=100, timestamp_sample=90, x=0., y=0., z=-3.,
                       vx=0., vy=0., vz=0., xy_valid=True, z_valid=True,
                       v_xy_valid=True, v_z_valid=True)
        n.lpos_cb(lpos)
        n.att_cb(Message(q=[1., 0., 0., 0.], timestamp=200, timestamp_sample=180))
        n.status_cb(VehicleStatus(timestamp=300, arming_state=2, nav_state=14,
                                 failsafe=False, pre_flight_checks_pass=True))
        n.mux_status_cb(Message(data='SYSTEM_SELECTED'))

    def tick(self, delta=0.02, **position_changes):
        self.node.test_time += delta
        self.fresh()
        self.node.lpos.__dict__.update(position_changes)
        self.node.control_loop()

    def test_valid_baseline_and_mux_only_heartbeat(self):
        self.assertEqual(self.node.safety_ok(), (True, ''))
        self.assertNotIn('/fmu/in/offboard_control_mode', self.node.publishers)
        self.assertIn('/fmu/in/trajectory_setpoint', self.node.subscriptions)

    def sim_clock(self, seconds):
        sec = int(seconds)
        self.node.sim_clock_cb(Message(clock=Message(sec=sec, nanosec=round((seconds-sec)*1e9))))

    def test_slow_simulation_status_remains_fresh_but_real_dropout_aborts(self):
        n = self.node = self.make_node(use_simulation_clock=True, status_timeout_s=5.)
        self.sim_clock(20.)
        self.fresh()
        n.mode = SYSID.Mode.TAKEOFF
        n.origin, n.hover_ref = SYSID.Vec3(), SYSID.Vec3(0., 0., -3.)
        # Reproduce the log: no new status for 1.505 OS seconds, while PX4
        # advances only 0.465 seconds and high-rate telemetry keeps arriving.
        n.test_time += 1.505
        self.sim_clock(20.465)
        n.lpos_cb(n.lpos)
        n.att_cb(n.att)
        n.mux_status_cb(Message(data='SYSTEM_SELECTED'))
        self.assertTrue(n.status_fresh())
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.TAKEOFF)
        n.test_time += 3.6
        self.sim_clock(21.581)
        n.lpos_cb(n.lpos)
        n.att_cb(n.att)
        n.mux_status_cb(Message(data='SYSTEM_SELECTED'))
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.ABORTED)
        self.assertEqual(n.pub_cmd.messages, [])

    def test_status_simulation_age_expires_even_with_large_wall_timeout(self):
        n = self.node = self.make_node(use_simulation_clock=True, status_timeout_s=5.)
        self.sim_clock(20.)
        self.fresh()
        n.test_time += 1.
        self.sim_clock(21.6)
        self.assertFalse(n.status_fresh())

    def test_phase_duration_uses_gazebo_time_and_wire_timestamp_uses_os_time(self):
        n = self.node = self.make_node(use_simulation_clock=True, status_timeout_s=5.)
        self.sim_clock(20.)
        self.fresh()
        n.hover_ref = SYSID.Vec3(0., 0., -3.)
        n.current_axis = 'N'
        n.transition(SYSID.Mode.POSITIVE)
        n.test_time += 3.
        self.sim_clock(20.93)
        self.fresh()
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.POSITIVE)
        self.assertAlmostEqual(n.phase_elapsed(), .93)
        self.assertEqual(n.pub_sp.messages[-1].timestamp, n.now_us())
        n.test_time += 2.
        self.sim_clock(21.55)
        self.fresh()
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.NEGATIVE)

    def test_simulation_clock_missing_frozen_or_reversed_prevents_flight(self):
        for failure in ('missing', 'frozen', 'reversed'):
            with self.subTest(failure=failure):
                n = self.node = self.make_node(use_simulation_clock=True, status_timeout_s=5.)
                self.fresh()
                if failure != 'missing':
                    self.sim_clock(20.)
                    self.fresh()
                if failure == 'frozen':
                    n.test_time += 1.6
                    self.sim_clock(20.)  # Repeated clock packets do not hide a pause.
                    self.fresh()
                elif failure == 'reversed':
                    self.sim_clock(19.)
                n.start_experiment()
                self.assertEqual(n.mode, SYSID.Mode.IDLE)
                self.assertIsNone(n.csv_file)
                self.assertEqual(n.pub_cmd.messages, [])
                n.mode = SYSID.Mode.TAKEOFF
                n.control_loop()
                self.assertEqual(n.mode, SYSID.Mode.ABORTED)

    def test_hardware_status_timeout_keeps_original_default(self):
        self.node.test_time += 1.51
        self.assertFalse(self.node.status_fresh())
        self.assertNotIn('/clock', self.node.subscriptions)

    def test_height_rate_settle_checks_motion_and_bounded_disagreement(self):
        n = self.node
        n.use_height_rate_for_settle = True
        n.lpos.vz, n.lpos.z_deriv = -.19, .01
        self.assertTrue(n.velocity_settled())
        for vz, rate in ((-.19, .2), (-.5, 0.), (0., math.nan), (0., math.inf)):
            n.lpos.vz, n.lpos.z_deriv = vz, rate
            self.assertFalse(n.velocity_settled())
        n.use_height_rate_for_settle = False
        n.lpos.vz, n.lpos.z_deriv = -.19, 0.
        self.assertFalse(n.velocity_settled())

    def test_height_derivative_invalid_or_unsafe_triggers_landing(self):
        n = self.node
        n.use_height_rate_for_settle = True
        for rate in (math.nan, math.inf, 3.):
            self.fresh()
            n.lpos.z_deriv = rate
            n.mode = SYSID.Mode.SETTLE
            n.control_loop()
            self.assertEqual(n.mode, SYSID.Mode.EMERGENCY_LAND)
        self.assertFalse(n.experiment_completed)

    def test_height_integral_is_bounded_and_recovers_from_saturation(self):
        n = self.node
        for _ in range(400):
            n.test_time += .02
            command = n.height_velocity(-.6, .45, .35)
            self.assertGreaterEqual(command, -.35)
        self.assertGreaterEqual(n.height_integral, -.25)
        before = n.height_integral
        for _ in range(100):
            n.test_time += .02
            n.height_velocity(.15, .45, .35)
        self.assertGreater(n.height_integral, before)
        n.height_integral = 0.
        for _ in range(100):
            n.test_time += .02
            n.height_velocity(-3., .55, .6)
        self.assertEqual(n.height_integral, 0.)  # No windup during a large climb.

    def test_vertical_doublet_never_contains_height_trim(self):
        n = self.node
        n.current_axis = 'D'
        n.height_integral = -.2
        for mode, expected in ((SYSID.Mode.POSITIVE, .35),
                               (SYSID.Mode.NEGATIVE, -.35), (SYSID.Mode.ZERO, 0.)):
            n.mode = mode
            n.phase_start_s = n.now_s()
            self.tick(z=-2.7)
            self.assertEqual(n.pub_sp.messages[-1].velocity[2], expected)
            self.assertEqual(n.hold_cmd.d, 0.)
            self.assertEqual(n.height_integral, -.2)

    def test_emergency_done_is_logged_as_incomplete_with_failure_details(self):
        n = self.node
        n.open_log()
        n.mode = SYSID.Mode.SETTLE
        n.phase_start_s -= n.settle_timeout
        n.control_loop()
        self.assertIn('z_error=', n.failure_reason)
        n.status.arming_state = 1
        n.control_loop()
        n.control_loop()
        with open(n.log_path, newline='') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-1]['state_phase'], 'DONE')
        self.assertEqual(rows[-1]['experiment_completed'], '0')
        self.assertIn('SETTLE phase timeout', rows[-1]['failure_reason'])

    def test_nonfinite_velocity_and_invalid_quaternion_rejected(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                self.fresh()
                self.node.lpos.vx = value
                self.assertFalse(self.node.safety_ok()[0])
        for q in ([math.nan]*4, [math.inf, 0., 0., 0.], [0.]*4, [2., 0., 0., 0.], [1., 0.]):
            with self.subTest(q=q):
                self.fresh()
                self.node.att.q = q
                self.assertFalse(self.node.safety_ok()[0])

    def test_invalid_velocity_flags_rejected(self):
        for field in ('v_xy_valid', 'v_z_valid', 'xy_valid', 'z_valid'):
            self.fresh()
            setattr(self.node.lpos, field, False)
            self.assertFalse(self.node.safety_ok()[0], field)

    def test_control_loss_never_sends_land_or_rearms(self):
        for change in ('disarm', 'mode', 'status_timeout', 'mux_timeout', 'failsafe'):
            with self.subTest(change=change):
                n = self.node = self.make_node()
                self.fresh()
                n.mode = SYSID.Mode.POSITIVE
                if change == 'disarm':
                    n.status.arming_state = 1
                elif change == 'mode':
                    n.status.nav_state = 3
                elif change == 'status_timeout':
                    n.last_status_rx_s = n.now_s() - 2.
                elif change == 'mux_timeout':
                    n.last_mux_rx_s = n.now_s() - 1.
                else:
                    n.status.failsafe = True
                n.control_loop()
                n.control_loop()
                self.assertEqual(n.mode, SYSID.Mode.ABORTED)
                self.assertEqual(n.pub_sp.messages, [])
                self.assertEqual(n.pub_cmd.messages, [])

    def test_another_mux_source_is_not_overridden(self):
        self.node.mux_status_cb(Message(data='GENERATOR_SELECTED'))
        self.node.control_loop()
        self.assertEqual(self.node.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.node.pub_mux_source.messages, [])

    def test_sensor_violation_lands_without_excitation(self):
        self.node.lpos.vx = math.nan
        self.node.control_loop()
        self.assertEqual(self.node.mode, SYSID.Mode.EMERGENCY_LAND)
        self.assertEqual(self.node.pub_sp.messages, [])
        self.assertEqual(self.node.pub_cmd.messages[-1].command, VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.assertEqual(self.node.pub_mux_source.messages[-1].data, 'PX4_LAND')

    def test_start_rejects_stale_telemetry_before_creating_log(self):
        self.node.mode = SYSID.Mode.IDLE
        self.node.last_lpos_rx_s -= 2.
        self.node.start_experiment()
        self.assertEqual(self.node.mode, SYSID.Mode.IDLE)
        self.assertIsNone(self.node.csv_file)

    def test_wait_ready_requires_selected_mux_before_arm(self):
        self.node.mode = SYSID.Mode.WAIT_READY
        self.node.auto_arm = True
        self.node.mux_status = 'HOLD_SELECTED'
        self.node.control_loop()
        self.assertEqual(self.node.pub_cmd.messages, [])
        self.assertEqual(self.node.mode, SYSID.Mode.WAIT_READY)
        self.fresh()
        self.node.control_loop()
        self.assertEqual(self.node.mode, SYSID.Mode.TAKEOFF)

    def test_preflight_nan_does_not_arm(self):
        self.node.mode = SYSID.Mode.WAIT_READY
        self.node.auto_arm = True
        self.node.lpos.vz = math.nan
        self.node.control_loop()
        self.assertEqual(self.node.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.node.pub_cmd.messages, [])

    def test_failed_preflight_checks_do_not_arm(self):
        self.node.mode = SYSID.Mode.WAIT_READY
        self.node.auto_arm = True
        self.node.status.pre_flight_checks_pass = False
        self.node.control_loop()
        self.assertEqual(self.node.pub_cmd.messages, [])
        self.assertEqual(self.node.mode, SYSID.Mode.WAIT_READY)

    def test_hover_workflow_does_not_rearm_after_disarm(self):
        self.node.mode = SYSID.Mode.WAIT_READY
        self.node.start_from_hover = True
        self.node.auto_arm = True
        self.node.status.arming_state = 1
        self.node.control_loop()
        self.assertEqual(self.node.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.node.pub_cmd.messages, [])

    def test_phase_boundary_csv_matches_published_command(self):
        n = self.node
        n.open_log()
        n.phase_start_s -= n.t_pos
        n.px4_sp_cb(Message(timestamp=999, position=[math.nan]*3,
                            velocity=[0.6, 0., 0.], yaw=0.))
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.NEGATIVE)
        n.log_loop()
        n.close_log()
        with open(n.log_path, newline='') as stream:
            row = next(csv.DictReader(stream))
        self.assertEqual(row['phase'], 'POSITIVE')
        self.assertEqual(row['state_phase'], 'NEGATIVE')
        self.assertEqual(float(row['exp_vn']), 0.8)
        self.assertEqual(float(row['px4_vn']), 0.6)
        self.assertEqual(row['px4_att_timestamp_sample_us'], '180')
        self.assertEqual(row['px4_output_sp_timestamp_us'], '999')
        self.assertEqual(row['mux_status'], 'SYSTEM_SELECTED')
        self.assertEqual(float(row['att_rx_age_s']), 0.)

    def test_csv_marks_missing_and_fresh_instrumentation(self):
        n = self.node
        n.open_log()
        n.log_loop()
        n.att_sp_cb(Message(timestamp=10, q_d=[1., 0., 0., 0.]))
        n.thr_sp_cb(Message(timestamp=11, xyz=[0., 0., -.5]))
        n.tor_sp_cb(Message(timestamp=12, xyz=[.1, .2, .3]))
        n.angvel_cb(Message(timestamp=13, xyz=[.4, .5, .6]))
        n.log_loop()
        n.close_log()
        with open(n.log_path, newline='') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual([r['instrumentation_complete'] for r in rows], ['0', '1'])
        self.assertEqual(float(rows[1]['thrust_sp_z']), -.5)
        self.assertEqual(float(rows[1]['q_rad_s']), .5)

    def test_settle_requires_continuous_position_and_velocity_stability(self):
        n = self.node
        n.mode = SYSID.Mode.SETTLE
        self.tick(vx=0.5)
        self.tick(6., vx=0.5)
        self.assertEqual(n.mode, SYSID.Mode.SETTLE)
        self.tick()
        self.tick(3.)
        self.tick(x=0.5)
        self.assertIsNone(n.settle_inside_since_s)
        self.tick()
        self.tick(5.1)
        self.assertEqual(n.mode, SYSID.Mode.POSITIVE)

    def test_recenter_requires_low_velocity(self):
        n = self.node
        n.mode = SYSID.Mode.RECENTER
        self.tick(vx=0.5)
        self.tick(3., vx=0.5)
        self.assertEqual(n.mode, SYSID.Mode.RECENTER)
        self.tick()
        self.tick(2.1)
        self.assertEqual(n.mode, SYSID.Mode.HOLD)

    def test_takeoff_holds_xy_and_waits_for_slow_velocity(self):
        n = self.node
        n.mode = SYSID.Mode.TAKEOFF
        self.tick(x=0.4, z=-1.)
        self.assertLess(n.pub_sp.messages[-1].velocity[0], 0.)
        self.assertLess(n.pub_sp.messages[-1].velocity[2], 0.)
        self.tick(vz=-0.5)
        self.tick(2., vz=-0.5)
        self.assertEqual(n.mode, SYSID.Mode.TAKEOFF)
        self.tick()
        self.tick(1.6)
        self.assertEqual(n.mode, SYSID.Mode.SETTLE)

    def test_phase_timeouts(self):
        for mode, attr, expected in (
            (SYSID.Mode.WAIT_READY, 'ready_timeout', SYSID.Mode.ABORTED),
            (SYSID.Mode.TAKEOFF, 'takeoff_timeout', SYSID.Mode.EMERGENCY_LAND),
            (SYSID.Mode.SETTLE, 'settle_timeout', SYSID.Mode.EMERGENCY_LAND),
            (SYSID.Mode.RECENTER, 'recenter_timeout', SYSID.Mode.EMERGENCY_LAND),
        ):
            with self.subTest(mode=mode):
                self.fresh()
                self.node.mode = mode
                self.node.phase_start_s = self.node.now_s() - getattr(self.node, attr)
                self.node.control_loop()
                self.assertEqual(self.node.mode, expected)

    def test_landing_needs_fresh_status_to_confirm_disarm(self):
        n = self.node
        n.mode = SYSID.Mode.LAND
        n.status.arming_state = 1
        n.last_status_rx_s -= 2.
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.LAND)
        n.last_status_rx_s = n.now_s()
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.DONE)

    def test_invalid_parameters_fail_before_publishers(self):
        for values in (dict(repeats=0), dict(axes='N,X'), dict(axes='N,N'),
                       dict(control_rate_hz=0.), dict(positive_duration_s=math.nan),
                       dict(n_amplitude_mps=4.), dict(max_tilt_deg=100.),
                       dict(height_hold_ki=-.1), dict(height_hold_integral_limit_mps=0.),
                       dict(max_settled_vertical_rate_difference_mps=math.nan),
                       dict(settle_timeout_s=2.), dict(yaw_setpoint_rad=math.inf)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.make_node(**values)

    def test_supervision_stops_selecting_system_on_control_loss(self):
        manager = SUPERVISION.MissionManager()
        manager.state = SUPERVISION.MissionState.SYSTEM_ID
        manager.sysid_event_callback(Message(data='POSITIVE->ABORTED OFFBOARD control released'))
        manager.control_loop()
        self.assertEqual(manager.state, SUPERVISION.MissionState.SYSTEM_ABORTED)
        self.assertEqual(manager.mux_source_pub.messages, [])
        self.assertEqual(manager.sysid_command_pub.messages, [])

    def test_supervision_handles_rejected_start(self):
        manager = SUPERVISION.MissionManager()
        manager.state = SUPERVISION.MissionState.SYSTEM_ID
        manager.sysid_event_callback(Message(data='START_REJECTED local-position timeout'))
        manager.control_loop()
        self.assertEqual(manager.state, SUPERVISION.MissionState.SYSTEM_ABORTED)
        self.assertEqual([m.data for m in manager.mux_source_pub.messages], ['PX4_LAND'])

    def test_complete_single_axis_run_and_csv(self):
        n = self.node
        n.mode = SYSID.Mode.IDLE
        n.auto_arm = n.auto_land = True
        n.start_experiment()
        self.assertEqual(n.mode, SYSID.Mode.PRESTREAM)
        for delta, altitude, expected in (
            (2.1, -3., SYSID.Mode.WAIT_READY),
            (0.02, -3., SYSID.Mode.TAKEOFF),
            (0.02, -6., SYSID.Mode.TAKEOFF),
            (1.6, -6., SYSID.Mode.SETTLE),
            (0.02, -6., SYSID.Mode.SETTLE),
            (5.1, -6., SYSID.Mode.POSITIVE),
            (0.02, -6., SYSID.Mode.POSITIVE),
            (1.6, -6., SYSID.Mode.NEGATIVE),
            (0.02, -6., SYSID.Mode.NEGATIVE),
            (1.6, -6., SYSID.Mode.ZERO),
            (0.02, -6., SYSID.Mode.ZERO),
            (1.1, -6., SYSID.Mode.RECENTER),
            (0.02, -6., SYSID.Mode.RECENTER),
            (2.1, -6., SYSID.Mode.LAND),
        ):
            self.tick(delta, z=altitude)
            self.assertEqual(n.mode, expected)
            n.log_loop()
        n.control_loop()
        n.status.arming_state = 1
        n.control_loop()
        n.control_loop()
        self.assertEqual(n.mode, SYSID.Mode.DONE)
        self.assertIsNone(n.csv_file)
        with open(n.log_path, newline='') as stream:
            rows = list(csv.DictReader(stream))
        positives = [r for r in rows if r['phase'] == 'POSITIVE']
        negatives = [r for r in rows if r['phase'] == 'NEGATIVE']
        self.assertTrue(positives)
        self.assertTrue(negatives)
        self.assertTrue(all(float(r['exp_vn']) > 0. for r in positives))
        self.assertTrue(all(float(r['exp_vn']) < 0. for r in negatives))


class SysIdIntegrationTests(unittest.TestCase):
    """Real sequencer/mux/supervision callbacks wired together without DDS."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.clock = 100.
        clock_patch = patch.object(MUX.time, 'monotonic', lambda: self.clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)
        with patch.object(Node, 'overrides', dict(mode='SI_1', axes='N,E,D', repeats=2,
                                                 auto_arm_and_offboard=True,
                                                 auto_land_after_finish=True,
                                                 log_directory=self.tmp.name)):
            self.sysid = SYSID.SysIdExperiment()
        self.addCleanup(self.sysid.close_log)
        self.mux = MUX.SetpointMux()
        self.manager = SUPERVISION.MissionManager()
        self.manager.state = SUPERVISION.MissionState.SYSTEM_ID
        self.pulse_edges = []

        def route_request(msg):
            self.mux.system_sp_callback(msg)
            n = self.sysid
            if n.mode in (SYSID.Mode.POSITIVE, SYSID.Mode.NEGATIVE):
                edge = (n.current_axis, n.repeat_index + 1, n.mode.name)
                if not self.pulse_edges or self.pulse_edges[-1] != edge:
                    self.pulse_edges.append(edge)

        self.sysid.pub_sp.callback = route_request
        self.sysid.pub_mux_source.callback = self.mux.source_callback
        self.sysid.pub_event.callback = self.manager.sysid_event_callback
        self.manager.mux_source_pub.callback = self.mux.source_callback
        self.manager.mission_state_pub.callback = self.mux.mission_state_callback
        self.mux.status_pub.callback = self.sysid.mux_status_cb
        self.mux.traj_pub.callback = self.sysid.px4_sp_cb
        self.feed()
        self.sysid.origin = SYSID.Vec3()
        self.sysid.hover_ref = SYSID.Vec3(0., 0., -3.)
        self.sysid.current_axis = 'N'

    def feed(self, pos=(0., 0., -3.), vel=(0., 0., 0.), armed=2, nav=14, status_update=True,
             velocity_bias=0.):
        for node in (self.sysid, self.mux, self.manager):
            node.test_time = self.clock
        stamp = int(self.clock * 1e6)
        if self.sysid.use_simulation_clock:
            sec = int(self.simulation_time)
            self.sysid.sim_clock_cb(Message(clock=Message(
                sec=sec, nanosec=round((self.simulation_time-sec)*1e9))))
        lpos = Message(timestamp=stamp, timestamp_sample=stamp - 1000,
                       x=pos[0], y=pos[1], z=pos[2], vx=vel[0], vy=vel[1],
                       vz=vel[2]+velocity_bias, z_deriv=vel[2],
                       heading=0., xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True)
        status = VehicleStatus(timestamp=stamp, arming_state=armed, nav_state=nav,
                               failsafe=False, pre_flight_checks_pass=True)
        self.sysid.lpos_cb(lpos)
        if status_update:
            self.sysid.status_cb(status)
        self.sysid.att_cb(Message(timestamp=stamp, timestamp_sample=stamp-2000,
                                  q=[1., 0., 0., 0.]))
        self.mux.local_position_callback(lpos)
        self.mux.vehicle_status_callback(status)

    def select_system(self):
        self.manager.control_loop()
        self.clock += 0.2
        self.feed()
        self.sysid.mode = SYSID.Mode.PRESTREAM
        self.sysid.phase_start_s = self.clock
        self.sysid.control_loop()
        self.mux.control_loop()
        self.assertEqual(self.sysid.mux_status, 'SYSTEM_SELECTED')
        self.sysid.mode = SYSID.Mode.POSITIVE
        self.sysid.phase_start_s = self.clock

    def test_system_velocity_request_is_forwarded_by_actual_mux(self):
        self.select_system()
        self.sysid.control_loop()
        self.mux.control_loop()
        output = self.mux.traj_pub.messages[-1]
        heartbeat = self.mux.offboard_pub.messages[-1]
        self.assertEqual(output.velocity, [0.8, 0., 0.])
        self.assertTrue(all(math.isnan(v) for v in output.position))
        self.assertTrue(heartbeat.velocity)
        self.assertFalse(heartbeat.position)
        self.assertIs(self.sysid.px4_sp, output)

    def test_native_land_handoff_stops_actual_mux_heartbeat(self):
        self.select_system()
        count = len(self.mux.offboard_pub.messages)
        self.sysid.transition(SYSID.Mode.LAND, 'integration landing')
        self.sysid.control_loop()
        self.manager.control_loop()
        self.mux.control_loop()
        self.assertEqual(self.manager.state, SUPERVISION.MissionState.SYSTEM_LAND)
        self.assertEqual(self.mux.source, 'PX4_LAND')
        self.assertEqual(len(self.mux.offboard_pub.messages), count)
        self.assertEqual(self.sysid.pub_cmd.messages[-1].command, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def test_control_takeover_stops_mux_without_land_command(self):
        self.select_system()
        count = len(self.mux.offboard_pub.messages)
        self.feed(nav=3)
        self.sysid.control_loop()
        self.manager.control_loop()
        self.mux.control_loop()
        self.assertEqual(self.sysid.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.manager.state, SUPERVISION.MissionState.SYSTEM_ABORTED)
        self.assertEqual(len(self.mux.offboard_pub.messages), count)
        self.assertEqual(self.sysid.pub_cmd.messages, [])

    def test_mux_stale_request_fallback_aborts_experiment(self):
        self.select_system()
        self.clock += 0.6
        self.feed()
        self.mux.control_loop()
        self.assertEqual(self.sysid.mux_status, 'SYSTEM_WAIT_FRESH_HOLD')
        self.sysid.control_loop()
        self.manager.control_loop()
        self.mux.control_loop()
        self.assertEqual(self.sysid.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.sysid.pub_cmd.messages, [])
        self.assertEqual(self.mux.source, 'PX4_LAND')

    def test_different_mux_source_survives_supervisor_abort(self):
        self.select_system()
        self.mux.source_callback(Message(data='GENERATOR'))
        self.clock += 0.2
        self.feed()
        self.mux.generator_sp_callback(self.sysid.pub_sp.messages[-1])
        self.mux.control_loop()
        self.sysid.control_loop()
        self.manager.control_loop()
        self.assertEqual(self.sysid.mode, SYSID.Mode.ABORTED)
        self.assertEqual(self.mux.source, 'GENERATOR')

    def test_three_axes_two_repeats_with_velocity_lag_and_real_mux_rates(self):
        self.run_velocity_plant()

    def test_three_axes_three_repeats_at_recorded_simulation_speed(self):
        self.sysid.use_simulation_clock = True
        self.sysid.status_timeout = 5.
        self.sysid.repeats = 3
        self.simulation_time = 20.
        self.run_velocity_plant(speed=.31, status_period=.5)

    def test_recorded_vertical_bias_reproduces_original_settle_failure(self):
        self.sysid.repeats = 3
        self.sysid.height_hold_ki = 0.
        with self.assertRaisesRegex(AssertionError, 'EMERGENCY_LAND'):
            self.run_velocity_plant(vertical_bias=-.19)
        self.assertEqual(self.sysid.completed_runs, 4)
        self.assertIn('SETTLE phase timeout', self.sysid.failure_reason)
        self.assertFalse(self.sysid.experiment_completed)

    def test_recorded_vertical_bias_completes_all_nine_doublets(self):
        self.sysid.use_simulation_clock = True
        self.sysid.use_height_rate_for_settle = True
        self.sysid.status_timeout = 5.
        self.sysid.repeats = 3
        self.simulation_time = 20.
        self.run_velocity_plant(speed=.31, status_period=.5, vertical_bias=-.19)

    def run_velocity_plant(self, speed=1., status_period=0., vertical_bias=0.):
        n = self.sysid
        pos, vel = [0., 0., 0.], [0., 0., 0.]
        landing = False
        sim_dt = .01 * speed
        last_status_sim = -1e9
        bias = 0.

        def vehicle_command(msg):
            nonlocal landing
            if msg.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
                landing = True

        n.pub_cmd.callback = vehicle_command
        self.feed(pos, vel)
        self.manager.control_loop()
        n.command_cb(Message(data='start'))
        self.assertEqual(n.mode, SYSID.Mode.PRESTREAM)
        for index in range(round(240. / sim_dt)):
            self.clock += 0.01
            if n.use_simulation_clock:
                self.simulation_time += sim_dt
            # Reproduce a developing EKF velocity offset after N x3 and E x1.
            if n.current_axis == 'E' and n.repeat_index == 1 and n.mode == SYSID.Mode.SETTLE:
                bias = vertical_bias
            if landing:
                target = [0., 0., 0.5 if pos[2] < -0.03 else 0.]
            elif self.mux.source != 'PX4_LAND' and self.mux.traj_pub.messages:
                sp = self.mux.traj_pub.messages[-1]
                target = [0.8*(sp.position[i]-pos[i]) if math.isfinite(sp.position[i])
                          else sp.velocity[i] for i in range(3)]
                if math.isnan(sp.position[2]):
                    # PX4 blends vz and z_deriv for nonzero velocity-only Z input.
                    weighting = min(abs(sp.velocity[2]) / .7, 1.)
                    target[2] -= (1.-weighting) * bias
            else:
                target = [0., 0., 0.]
            for axis in range(3):
                vel[axis] += (target[axis] - vel[axis]) * (sim_dt / 0.25)
                pos[axis] += vel[axis] * sim_dt
            armed = 1 if landing and pos[2] >= -0.03 else 2
            sim_time = index * sim_dt
            status_update = sim_time-last_status_sim >= status_period
            if status_update:
                last_status_sim = sim_time
            self.feed(pos, vel, armed=armed, nav=18 if landing else 14,
                      status_update=status_update, velocity_bias=bias)
            if index % 10 == 0:
                self.manager.control_loop()  # 10 Hz
            if index % 2 == 0:
                n.control_loop()  # 50 Hz
            if index % 5 == 0:
                self.mux.control_loop()  # 20 Hz
            if index % 2 == 0:
                n.log_loop()
            if n.mode in (SYSID.Mode.ABORTED, SYSID.Mode.EMERGENCY_LAND):
                self.fail(f'Unexpected {n.mode.name}: {[m.data for m in n.pub_event.messages[-3:]]}')
            if n.mode == SYSID.Mode.DONE:
                n.control_loop()
                break
        else:
            self.fail(f'Sequence failed to complete within 240 simulated seconds: {n.mode.name}')
        expected = [(axis, repeat, phase) for axis in ('N', 'E', 'D')
                    for repeat in range(1, n.repeats+1) for phase in ('POSITIVE', 'NEGATIVE')]
        self.assertEqual(self.pulse_edges, expected)
        self.assertTrue(landing)
        self.assertTrue(n.experiment_completed)
        self.assertEqual(n.completed_runs, len(n.axes)*n.repeats)
        self.assertIsNone(n.csv_file)
        with open(n.log_path, newline='') as stream:
            rows = list(csv.DictReader(stream))
        for row in rows:
            if row['phase'] in ('POSITIVE', 'NEGATIVE'):
                value = float(row[{'N': 'exp_vn', 'E': 'exp_ve', 'D': 'exp_vd'}[row['axis']]])
                self.assertGreater(value if row['phase'] == 'POSITIVE' else -value, 0.)
                if row['axis'] == 'D':
                    self.assertEqual(float(row['hold_vd']), 0.)
                    self.assertEqual(float(row['final_vd']), value)
        self.assertEqual(rows[-1]['experiment_completed'], '1')
        self.assertTrue(any(r['px4_output_sp_timestamp_us'] != '0' for r in rows))
        self.assertTrue(any(math.isfinite(float(r['px4_vn'])) for r in rows))
        if n.use_simulation_clock:
            self.assertGreater(max(float(r['status_rx_age_s']) for r in rows), 1.5)
            for axis in ('N', 'E', 'D'):
                for repeat in range(1, n.repeats+1):
                    for phase in ('POSITIVE', 'NEGATIVE'):
                        times = [float(r['command_experiment_time_s']) for r in rows
                                 if r['phase']==phase and r['axis']==axis and int(r['repeat'])==repeat]
                        self.assertAlmostEqual(max(times)-min(times), 1.5, delta=.03)


if __name__ == '__main__':
    unittest.main()
