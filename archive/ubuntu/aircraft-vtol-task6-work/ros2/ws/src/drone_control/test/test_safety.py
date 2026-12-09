"""Real safety/mux callbacks with transport-only doubles; no ARM or flight."""
import importlib
import json
import math
import sys
import unittest
import numpy as np
from unittest.mock import patch

from test_generator_ros_adapter import Message, Node, VehicleCommand, VehicleStatus, install_transport_doubles, local, status


class SafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        modules = install_transport_doubles()
        VehicleStatus.ARMING_STATE_DISARMED = 1
        VehicleCommand.VEHICLE_CMD_NAV_LAND = 21
        for name in ('SensorCombined', 'VehicleLandDetected'):
            setattr(modules['px4_msgs.msg'], name, Message)
        cls.module_patch = patch.dict(sys.modules, modules)
        cls.module_patch.start()
        cls.logger_patch = patch.object(Node, 'get_logger', lambda _: Message(
            info=lambda s: None, warn=lambda s: None, error=lambda s: None, fatal=lambda s: None))
        cls.logger_patch.start()
        cls.safety_module = importlib.import_module('drone_control.safety')
        cls.mux_module = importlib.import_module('drone_control.setpoint_mux')
        cls.generator_module = importlib.import_module('drone_control.generator_tracking')
        cls.supervision_module = importlib.import_module('drone_control.supervision')

    @classmethod
    def tearDownClass(cls):
        for name in ('safety', 'setpoint_mux', 'generator_tracking', 'supervision'):
            sys.modules.pop('drone_control.'+name, None)
        cls.logger_patch.stop()
        cls.module_patch.stop()

    def setUp(self):
        self.now = 100.0
        self.sample = 1_000_000
        self.clock = patch('time.monotonic', side_effect=lambda: self.now)
        self.clock.start()
        self.node = self.safety_module.SafetyMonitor()
        self.node.require_dtc_safety = False  # legacy regression; DTC-required paths tested separately
        self.node.get_clock = lambda: Message(now=lambda: Message(nanoseconds=int(self.now*1e9)))
        self.refresh(arming_state=1, x=0., z=0.)
        self.refresh(arming_state=2, x=0., z=0.)
        self.refresh(x=60., z=-30.)

    def tearDown(self):
        self.clock.stop()

    def refresh(self, **updates):
        self.sample += 50_000
        p = {k:v for k,v in updates.items() if k in ('x','y','z','vx','vy','vz','xy_reset_counter','z_reset_counter','heading_reset_counter','ref_timestamp','xy_valid')}
        s = {k:v for k,v in updates.items() if k not in p}
        self.node.local_position_callback(local(self.sample, **p))
        self.node.vehicle_status_callback(status(self.sample, **s))
        self.node.attitude_callback(Message(timestamp=self.sample, q=[1.,0.,0.,0.]))
        self.sensor()

    def sensor(self, extra=0., **updates):
        values = dict(timestamp=self.sample+1, gyro_rad=[0.,0.,0.],
                      accelerometer_timestamp_relative=0, accelerometer_clipping=0,
                      accelerometer_m_s2=[extra*self.node.gravity_mps2,0.,-self.node.gravity_mps2])
        values.update(updates)
        self.node.angular_velocity_callback(Message(**values))

    def step(self, dt=.05, **updates):
        self.now += dt
        self.refresh(**updates)
        self.node.control_loop()

    def commands(self, code):
        return [m for m in self.node.command_pub.messages if m.command == code]

    def plan(self, **updates):
        values = dict(active=True,id='test',kind='BACK',start=[0.,0.,-30.],end=[300.,0.,-30.],
                      target_speed_mps=2.,cross_track_m=10.)
        values.update(updates)
        self.node.transition_plan_callback(Message(data=json.dumps(values)))

    def test_original_safety_functions_and_topics_preserved(self):
        for name in ('local_position_callback','validate_parameters','now_us','attitude_callback',
                     'angular_velocity_callback','vehicle_status_callback','land_detected_callback',
                     'mission_state_callback','command_ack_callback','normalize_command',
                     'emergency_command_callback','reset_detection','publish_status',
                     'request_mission_failsafe','request_land','trigger_emergency',
                     'vehicle_status_is_fresh','sensors_are_fresh','publish_normal_status','control_loop'):
            self.assertTrue(callable(getattr(self.node, name)), name)
        self.assertNotIn('/fmu/in/offboard_control_mode', self.node.publishers)
        self.assertNotIn('/fmu/in/trajectory_setpoint', self.node.publishers)

    def test_horizontal_g_is_detected_despite_raw_norm_near_one_g(self):
        self.sample += 10
        self.sensor(extra=.401)
        self.assertAlmostEqual(self.node.extra_acceleration_g, .401)
        self.node.control_loop()
        self.assertTrue(self.node.emergency_active)
        self.assertIn('EXTRA_ACCELERATION_ABORT', self.node.emergency_reason)

    def test_hover_is_zero_additional_g(self):
        self.assertAlmostEqual(self.node.extra_acceleration_g, 0.)

    def test_dtc_float32_feedback_debug_is_json_serializable(self):
        data = np.zeros(58, dtype=np.float32)
        data[0] = 1.
        data[4] = .25
        data[10] = 12.
        self.node.dtc_feedback_callback(Message(id=38101, name=list(b'VT_DTC_OU\0'),
                                                timestamp=self.sample+1, data=data))
        self.assertTrue(all(type(v) is float for v in self.node.dtc_feedback))
        self.node.dtc_publish_decision(self.now)
        payload = json.loads(self.node.transition_debug_pub.messages[-1].data)
        self.assertAlmostEqual(payload['pusher'], .25)
        self.assertEqual(payload['sequence'], 13)
        self.assertAlmostEqual(payload['extra_g'], self.node.extra_acceleration_g)
        self.assertTrue(all(type(v) is float for v in self.node.dtc_decision_pub.messages[-1].data))

    def test_dtc_debug_normalizes_numpy_numbers_and_booleans(self):
        n = self.node
        n.dtc_feedback = list(np.zeros(58, dtype=np.float32))
        n.dtc_feedback[4] = .375
        n.dtc_remaining = np.float32(42.5)
        n.dtc_required = np.float32(12.5)
        n.dtc_action = np.int32(1)
        n.dtc_sequence = np.int32(2)
        n.dtc_mc_safe, n.dtc_fw_safe = np.bool_(True), np.bool_(False)
        n.extra_acceleration_g = np.float32(math.nan)
        with patch.object(n, 'dtc_health', return_value=(np.bool_(True), np.bool_(True), np.bool_(False))):
            n.dtc_publish_decision(self.now)
        text = n.transition_debug_pub.messages[-1].data
        payload = json.loads(text)
        self.assertEqual(payload['remaining_m'], 42.5)
        self.assertEqual(payload['health'], [True, True, False])
        self.assertIs(payload['mc_safe'], True)
        self.assertIsNone(payload['extra_g'])
        self.assertNotIn('NaN', text)
        self.assertNotIn('Infinity', text)

    def test_legacy_transition_debug_normalizes_numpy_scalars(self):
        self.plan()
        self.node.extra_acceleration_g = np.float32(.1)
        with patch.object(self.node, 'transition_distance_check',
                          return_value=(True, 'TRANSITION_DISTANCE_OK', np.float32(42.5), np.float32(12.5))):
            self.node.monitor_transition(self.now)
        payload = json.loads(self.node.transition_debug_pub.messages[-1].data)
        self.assertEqual(payload['remaining_m'], 42.5)
        self.assertEqual(payload['required_m'], 12.5)
        self.assertIs(payload['limited'], False)

    def test_dtc_health_returns_native_booleans_for_float32_feedback(self):
        n = self.node
        n.dtc_model_error = ''
        n.dtc_feedback = np.zeros(58, dtype=np.float32)
        n.dtc_feedback_at = self.now
        for index in (8, 9, 12, 13, 14, 16, 21):
            n.dtc_feedback[index] = 1.
        m = n.dtc_model
        n.dtc_feedback[22:29] = [m.output_rate_per_s, m.output_jerk_per_s2,
                                 m.rotor_attitude_floor, n.dtc_freeze_s, m.max_extra_g,
                                 n.abort_extra_acceleration_g, m.pitch_rate_rad_s]
        health = n.dtc_health(self.now)
        self.assertEqual(health, (True, True, True))
        self.assertTrue(all(type(value) is bool for value in health))

    def test_tilted_stationary_specific_force_compensates_gravity(self):
        angle = math.radians(30.)
        self.sample += 10
        self.node.attitude_callback(Message(timestamp=self.sample, q=[math.cos(angle/2),0.,math.sin(angle/2),0.]))
        g = self.node.gravity_mps2
        self.sensor(accelerometer_m_s2=[g*math.sin(angle),0.,-g*math.cos(angle)])
        self.assertAlmostEqual(self.node.extra_acceleration_g, 0., places=8)

    def test_03_g_limits_new_transition_without_04_abort(self):
        self.plan()
        self.sample += 10
        self.sensor(extra=.31)
        self.node.monitor_transition(self.now)
        self.assertFalse(self.node.emergency_active)
        self.assertTrue(self.node.g_limited)
        self.assertEqual(self.node.transition_status_pub.messages[-1].data, 'LIMITED|test')

    def test_04_boundary_not_abort_until_exceeded(self):
        self.sample += 10
        self.sensor(extra=.4)
        self.node.monitor_transition(self.now)
        self.assertFalse(self.node.emergency_active)

    def test_stopping_distance_includes_reaction_and_margin(self):
        f = self.node.transition_required_distance
        self.assertAlmostEqual(f(20.,2.,2.,.5,10.,1.),121.)
        self.assertAlmostEqual(f(0.,0.,2.,.5,10.),10.)

    def test_short_corridor_aborts_before_end(self):
        self.refresh(x=0.,vx=20.,vehicle_type=2,in_transition_mode=True,in_transition_to_fw=True)
        self.plan(end=[100.,0.,-30.])
        ok, reason, remain, required = self.node.transition_distance_check(self.now)
        self.assertFalse(ok)
        self.assertEqual(reason,'TRANSITION_DISTANCE_INSUFFICIENT')
        self.assertGreater(remain,0.)
        self.assertGreater(required,remain)
        self.node.monitor_transition(self.now)
        self.assertTrue(self.commands(3000))
        self.assertFalse(self.commands(21))

    def test_rotated_corridor_projection_and_cross_track(self):
        self.refresh(x=0.,y=60.,vy=20.)
        self.plan(end=[0.,300.,-30.])
        ok,_,remain,_ = self.node.transition_distance_check(self.now)
        self.assertTrue(ok)
        self.assertAlmostEqual(remain,240.)
        self.refresh(x=20.,y=60.)
        self.assertIn('DEVIATION', self.node.transition_distance_check(self.now)[1])

    def test_lateral_braking_margin_predicts_corridor_exit(self):
        self.refresh(x=60.,vx=10.,vy=10.)
        self.plan()
        self.assertIn('LATERAL_BRAKING_MARGIN', self.node.transition_distance_check(self.now)[1])

    def test_transition_altitude_loss_aborts(self):
        self.refresh(x=60.,z=-24.)
        self.plan()
        self.assertIn('ALTITUDE_LOSS', self.node.transition_distance_check(self.now)[1])

    def test_unknown_or_stale_plan_aborts_active_transition(self):
        self.refresh(vehicle_type=2,in_transition_mode=True)
        self.node.monitor_transition(self.now)
        self.assertTrue(self.node.emergency_active)
        self.assertIn('PLAN_MISSING', self.node.emergency_reason)

    def test_clipped_acceleration_not_treated_as_safe(self):
        self.plan()
        self.sample += 10
        self.sensor(accelerometer_clipping=1)
        self.node.monitor_transition(self.now)
        self.assertTrue(self.node.emergency_active)

    def test_front_transition_uses_true_airspeed_and_ground_speed(self):
        self.refresh(x=0.,vx=5.)
        self.plan(kind='FRONT',target_speed_mps=20.)
        self.node.airspeed_callback(Message(timestamp=self.sample,true_airspeed_m_s=10.,
                                          airspeed_sensor_measurement_valid=True,selected_airspeed_index=1))
        ok,_,_,required = self.node.transition_distance_check(self.now)
        self.assertTrue(ok)
        self.assertGreater(required,100.)

    def test_manual_emergency_goes_mc_then_home_then_land(self):
        self.refresh(x=60.,vx=15.,vehicle_type=2)
        self.node.emergency_command_callback(Message(data='Emergency landing'))
        self.assertEqual(self.node.emergency_phase,'MC_RECOVERY')
        self.assertEqual(self.commands(3000)[0].param1,3.)
        self.assertFalse(self.commands(21))
        sp = self.node.safety_trajectory_pub.messages[-1]
        self.assertTrue(all(math.isfinite(v) for v in sp.position))
        self.assertTrue(all(math.isnan(v) for v in sp.velocity))
        self.step(x=60.,vx=15.,vehicle_type=1)
        self.assertEqual(self.node.emergency_phase,'MC_BRAKE')
        self.assertGreater(self.node.safety_trajectory_pub.messages[-1].velocity[0],14.)
        for _ in range(250):
            self.step(x=60.,vx=0.)
            if self.node.emergency_phase == 'RETURN_HOME':
                break
        self.assertEqual(self.node.emergency_phase,'RETURN_HOME')
        self.assertFalse(self.commands(21))
        self.step(x=30.)
        self.assertFalse(self.commands(21))
        for _ in range(250):
            self.step(x=0.)
            if self.commands(21):
                break
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')
        self.assertTrue(self.commands(21))
        self.assertFalse(self.commands(400))

    def test_velocity_reference_combined_acceleration_and_jerk_limited(self):
        self.node.trigger_emergency('test')
        previous = [0.]*3
        for _ in range(200):
            self.now += .05
            self.node.publish_emergency_setpoint(self.now, [30.,30.,-10.])
            a = self.node.emergency_acceleration
            self.assertLessEqual(math.sqrt(sum(v*v for v in a)),2.000001)
            self.assertLessEqual(math.sqrt(sum((v-p)**2 for v,p in zip(a,previous))),.100001)
            previous = list(a)

    def test_ideal_velocity_tracking_returns_home_without_teleporting(self):
        self.refresh(x=60.,vx=20.)
        self.node.trigger_emergency('test')
        pos = list(self.node.current_pos)
        vel = list(self.node.current_vel)
        maximum_x = pos[0]
        for _ in range(2600):
            sp = self.node.safety_trajectory_pub.messages[-1]
            vel = list(sp.velocity)
            self.assertTrue(all(math.isfinite(v) for v in vel))
            pos = [p+v*.05 for p,v in zip(pos,vel)]
            maximum_x = max(maximum_x,pos[0])
            self.step(x=pos[0],y=pos[1],z=pos[2],vx=vel[0],vy=vel[1],vz=vel[2])
            if self.commands(21):
                break
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')
        self.assertLess(math.hypot(*pos[:2]),2.)
        self.assertLess(math.sqrt(sum(v*v for v in vel)),.5)
        self.assertGreater(maximum_x,150.)

    def test_negative_horizontal_g_also_aborts(self):
        self.sample += 10
        self.sensor(extra=-.41)
        self.node.monitor_transition(self.now)
        self.assertTrue(self.node.emergency_active)

    def test_ack_alone_does_not_confirm_mc_recovery(self):
        self.refresh(vehicle_type=2)
        self.node.trigger_emergency('test')
        self.node.command_ack_callback(Message(command=3000,result=0))
        self.step(vehicle_type=2)
        self.assertEqual(self.node.emergency_phase,'MC_RECOVERY')

    def test_rejected_emergency_command_uses_native_fallback(self):
        self.refresh(vehicle_type=2)
        self.node.trigger_emergency('test')
        self.node.command_ack_callback(Message(command=3000,result=2))
        self.step(vehicle_type=2)
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')

    def test_generator_transition_requires_matching_fresh_safety_assessment(self):
        import numpy as np
        g = self.generator_module
        gen = g.VTOLMissionManager()
        gen.telemetry.position = np.array([0.,0.,-30.])
        gen.controller.state = g._ControlState.TRANSITION_MC
        command = g.Command('transition',3.)
        def tick(now, telemetry):
            gen.controller.pending = g.PendingCommand(command,attempts=1,sent_at=now)
            return g.Decision(commands=[command])
        gen.controller.tick = tick
        gen._control_step()
        self.assertFalse(gen.vehicle_command_pub.messages)
        self.assertEqual(gen.controller.pending.attempts,0)
        gen.safety_transition_callback(Message(data='READY|wrong-id'))
        gen._control_step()
        self.assertFalse(gen.vehicle_command_pub.messages)
        gen.safety_transition_callback(Message(data='READY|'+gen.transition_plan_id))
        gen._control_step()
        self.assertEqual(gen.vehicle_command_pub.messages[-1].command,3000)
        gen.vehicle_command_pub.messages.clear()
        self.now += .6
        # Isolate assessment freshness from the independent executor stall guard.
        gen._last_control_wall = self.now - .05
        gen._control_step()
        self.assertFalse(gen.vehicle_command_pub.messages)

    def test_home_capture_is_arm_position_not_latest_airborne_position(self):
        self.assertEqual(self.node.emergency_home,[0.,0.,0.])
        self.refresh(x=90.,z=-40.)
        self.assertEqual(self.node.emergency_home,[0.,0.,0.])

    def test_heading_only_reset_preserves_position_references(self):
        self.assertTrue(self.node.emergency_home_valid)
        self.assertTrue(self.node.emergency_ground_z_valid)
        self.plan()
        self.refresh(heading_reset_counter=1)
        self.assertTrue(self.node.emergency_home_valid)
        self.assertTrue(self.node.emergency_ground_z_valid)
        self.assertEqual(self.node.emergency_home, [0., 0., 0.])
        self.assertIsNone(self.node.transition_plan)

    def test_frame_reset_invalidates_home_and_falls_back(self):
        self.node.trigger_emergency('test')
        self.step(x=500.,xy_reset_counter=1)
        self.assertFalse(self.node.emergency_home_valid)
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')

    def test_stale_position_does_not_continue_rth(self):
        self.node.trigger_emergency('test')
        self.now += 1.
        self.node.control_loop()
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')

    def test_mc_timeout_hands_control_to_px4(self):
        self.refresh(vehicle_type=2)
        self.node.trigger_emergency('test')
        self.step(dt=21.,vehicle_type=2)
        self.assertEqual(self.node.emergency_phase,'NAV_LAND')
        self.assertIn('MC_TRANSITION_TIMEOUT',self.node.emergency_reason)

    def test_repeated_emergency_does_not_restart_recovery(self):
        self.node.trigger_emergency('first')
        initial = self.node.emergency_started_at
        self.now += .2
        self.node.trigger_emergency('second')
        self.assertEqual(self.node.emergency_started_at,initial)
        self.assertEqual(self.node.emergency_reason,'first')

    def test_mux_priority_and_land_handoff(self):
        mux = self.mux_module.SetpointMux()
        mux.local_position_callback(local())
        mux.vehicle_status_callback(status())
        mux.source_callback(Message(data='GENERATOR'))
        mux.safety_status_callback(Message(data='EMERGENCY_RETURN_HOME|test'))
        sp = Message(timestamp=2,position=[math.nan]*3,velocity=[0.,0.,0.],acceleration=[0.,0.,0.],yaw=0.,yawspeed=math.nan)
        mux.safety_sp_callback(sp)
        self.assertIs(mux.select_setpoint()[0],sp)
        mux.safety_status_callback(Message(data='EMERGENCY_NAV_LAND|test'))
        mux.control_loop()
        self.assertFalse(mux.traj_pub.messages)
        self.assertFalse(mux.offboard_pub.messages)

    def test_mux_safety_process_loss_never_resumes_generator(self):
        mux = self.mux_module.SetpointMux()
        mux.safety_status_callback(Message(data='EMERGENCY_MC_BRAKE|test'))
        self.now += 1.
        self.assertTrue(mux.safety_active)
        self.assertIsNone(mux.select_setpoint()[0])

    def test_generator_stops_commands_on_emergency_status(self):
        gen = self.generator_module.VTOLMissionManager()
        gen.safety_status_callback(Message(data='EMERGENCY_MC_RECOVERY|test'))
        gen._control_step()
        self.assertFalse(gen.vehicle_command_pub.messages)
        self.assertFalse(gen.trajectory_setpoint_pub.messages)

    def test_supervision_accepts_reason_suffixed_failsafe(self):
        manager = self.supervision_module.MissionManager()
        manager.abort_callback(Message(data='FAILSAFE|test'))
        self.assertEqual(manager.state.name,'FAILSAFE')

    def test_duplicate_sensor_message_does_not_refresh_freshness(self):
        initial = self.node.last_acceleration_stamp
        self.now += .4
        self.sensor()
        self.assertEqual(self.node.last_acceleration_stamp,initial)

    def test_prearm_manual_emergency_clears_without_arm_command(self):
        self.refresh(arming_state=1,z=0.)
        self.node.emergency_command_callback(Message(data='Emergency landing'))
        self.node.control_loop()
        self.assertFalse(self.node.emergency_active)
        self.assertFalse(self.commands(400))


if __name__ == '__main__':
    unittest.main()
