"""No ARM: synthetic reachability and actual safety callback fault scenarios."""
from dataclasses import replace
import math
import time
import unittest
from unittest.mock import patch

from drone_control.dtc_reachability import DtcModel,DtcState,DtcReachability,G

MODEL = DtcModel(validated=True,airframe_id='SYNTHETIC_TEST_ONLY',
 pusher_max_thrust_n=40.,rho_min=1.225,rho_max=1.225,cl0_min=.4,cl0_max=.4,
 cl_alpha_per_rad=4.,cl_max=1.5,cd0_min=.04,cd0_max=.04,induced_drag_k=.06,
 stall_alpha_rad=.3,rotor_time_constant_s=.1,pusher_time_constant_s=.1,
 fw_min_true_airspeed_mps=22.,fw_max_true_airspeed_mps=35.,horizon_s=40.)

def state(v=10.,remaining=500.):
    lift=.5*1.225*v*v*.425*.4
    rotor=max(.15,(7*G-lift)/MODEL.rotor_max_thrust_n)
    push=.5*1.225*v*v*.425*(.04+.06*.4*.4)/40.
    return DtcState(v,v,30.,0.,0.,rotor,push,remaining)

class ReachabilityTests(unittest.TestCase):
    def setUp(self): self.engine=DtcReachability(MODEL)
    def test_synthetic_overlap(self):
        region,mc,fw=self.engine.classify(state())
        self.assertEqual(region,'OVERLAP')
        self.assertGreater(mc.distance_m,0.)
        self.assertLess(mc.distance_m,500.)
        self.assertGreater(fw.minimum_margin,0.)
    def test_committed_when_back_corridor_insufficient(self):
        region,mc,fw=self.engine.classify(state(22.,80.))
        self.assertEqual(region,'FW_ONLY_COMMITTED')
        self.assertFalse(mc.reachable); self.assertTrue(fw.reachable)
    def test_no_solution_with_short_corridor(self):
        self.assertEqual(self.engine.classify(state(10.,1.))[0],'OUTSIDE_OR_UNKNOWN')
    def test_no_solution_with_small_thrust(self):
        e=DtcReachability(replace(MODEL,rotor_max_thrust_n=20.))
        self.assertFalse(e.evaluate(state(),'MC').reachable)
    def test_all_uncertainty_vertices_required(self):
        e=DtcReachability(replace(MODEL,wind_acceleration_bound_mps2=8.))
        self.assertFalse(e.evaluate(state(),'FW').reachable)
    def test_unvalidated_model_rejected(self):
        e=DtcReachability(replace(MODEL,validated=False))
        self.assertEqual(e.evaluate(state(),'FW').reason,'DTC_MODEL_NOT_VALIDATED')
    def test_nonfinite_state_rejected(self):
        self.assertFalse(self.engine.evaluate(replace(state(),pitch_rad=math.nan),'MC').reachable)
    def test_missing_model_does_not_become_valid(self):
        self.assertTrue(DtcModel().errors())
        with self.assertRaises(ValueError): DtcModel.from_mapping({'rho_min':None})
    def test_unknown_model_keys_rejected(self):
        with self.assertRaises(ValueError): DtcModel.from_mapping({'validated':True,'unexpected':1})
    def test_g_bound_above_point_three_rejected(self):
        self.assertTrue(replace(MODEL,max_extra_g=.4).errors())
    def test_zero_motor_lag_rejected(self):
        self.assertTrue(replace(MODEL,rotor_time_constant_s=0.).errors())
    def test_subtle_validation_flag_types_rejected(self):
        self.assertTrue(replace(MODEL,validated='true').errors())

class DtcSafetyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import test_safety
        cls.legacy=test_safety.SafetyTests
        cls.legacy.setUpClass()
    @classmethod
    def tearDownClass(cls): cls.legacy.tearDownClass()
    def setUp(self):
        self.fixture=self.legacy()
        self.fixture.setUp()
        self.node=self.fixture.node
        self.node.require_dtc_safety=True
        self.node.dtc_model=MODEL
        self.node.dtc_engine=DtcReachability(MODEL)
        self.node.dtc_model_error=''
        self.node.last_airspeed_stamp=100.
        self.node.airspeed=10.
        self.health()
    def tearDown(self): self.fixture.tearDown()
    def health(self, **kw):
        f=[0.]*58
        for i in (0,8,9,12,13,14,16,21): f[i]=1.
        f[4],f[5]=state().pusher_collective,state().rotor_collective
        f[22:29]=[.3,.6,.15,.5,.3,.4,.1]
        for k,v in kw.items(): f[int(k[1:])]=v
        self.node.dtc_feedback=f; self.node.dtc_feedback_at=self.fixture.now
    def plan(self):
        self.fixture.plan()
        self.fixture.refresh(vx=10.,vehicle_type=2,in_transition_mode=True)
    def sensor(self, extra):
        self.fixture.sample += 100
        self.fixture.sensor(extra)
    def test_readiness_requires_firmware_and_model(self):
        self.node.dtc_update(100.)
        self.assertEqual(self.node.dtc_ready_pub.messages[-1].data,'READY')
        self.node.dtc_model_error='DTC_MODEL_UNVALIDATED'
        self.node.dtc_update(100.)
        self.assertTrue(self.node.dtc_ready_pub.messages[-1].data.startswith('BLOCKED'))
    def test_health_stale_not_healthy(self):
        self.assertEqual(self.node.dtc_health(101.),(False,False,False))
    def test_pusher_fault_keeps_mc_health(self):
        self.health(f21=0.)
        self.assertEqual(self.node.dtc_health(100.),(True,True,False))
    def test_allocator_torque_failure_disables_both(self):
        self.health(f14=0.)
        self.assertEqual(self.node.dtc_health(100.),(True,False,False))
    def test_parameter_mismatch_not_accepted(self):
        self.health(f22=.5)
        self.assertFalse(self.node.dtc_health(100.)[0])
    def test_gravity_compensated_point_four_aborts(self):
        self.plan(); self.node.dtc_mc_safe=True
        self.sensor(.41)
        self.node.dtc_monitor_transition(100.)
        self.assertEqual(self.node.emergency_phase,'MC_RECOVERY')
        self.assertEqual(self.node.dtc_action,3)
    def test_minor_warning_freezes_then_soft_abort(self):
        self.plan(); self.node.dtc_mc_safe=True
        self.sensor(.31)
        self.node.dtc_monitor_transition(100.)
        self.assertEqual(self.node.dtc_action,1)
        self.assertFalse(self.node.emergency_active)
        self.fixture.now+=.51; self.fixture.plan(); self.fixture.refresh(vx=10.,vehicle_type=2,in_transition_mode=True)
        self.health(); self.sensor(.31); self.node.dtc_mc_safe=True
        self.node.dtc_monitor_transition(self.fixture.now)
        self.assertEqual(self.node.dtc_action,2)
        self.assertEqual(self.node.emergency_phase,'MC_RECOVERY')
    def test_fw_only_minor_timeout_commits(self):
        self.plan(); self.node.dtc_fw_safe=True
        self.node.dtc_freeze_at=99.
        self.node.dtc_warning_rate = math.radians(5)
        self.node.roll_rate = math.radians(6)
        self.sensor(.2)
        self.node.roll_rate = math.radians(6)
        self.node.dtc_monitor_transition(100.)
        self.assertEqual(self.node.emergency_phase,'FW_RECOVERY')
        self.assertEqual(self.node.dtc_action,4)
    def test_fw_commit_requires_g_recovery_below_limit(self):
        self.plan(); self.node.dtc_fw_safe=True; self.node.dtc_freeze_at=99.
        self.sensor(.31)
        self.node.dtc_monitor_transition(100.)
        self.assertEqual(self.node.dtc_action,5)
    def test_late_front_prefers_fw_with_more_margin_and_less_transient(self):
        from drone_control.dtc_reachability import ReachabilityResult
        self.plan(); self.node.transition_plan['kind']='FRONT'
        self.node.airspeed=22.; self.node.dtc_mc_safe=self.node.dtc_fw_safe=True
        self.node.dtc_results=(ReachabilityResult(True,'test',rotor_target=.5,pusher_target=0.,pitch_target_rad=.1,minimum_margin=.2),
                              ReachabilityResult(True,'test',rotor_target=self.node.dtc_feedback[5],
                                  pusher_target=self.node.dtc_feedback[4],pitch_target_rad=0.,minimum_margin=.7))
        self.assertTrue(self.node.dtc_prefer_fw())
    def test_hard_abort_never_bypasses_g_bound_with_fw_commit(self):
        self.plan(); self.node.dtc_fw_safe=True
        self.sensor(.41)
        self.node.dtc_monitor_transition(100.)
        self.assertEqual(self.node.emergency_phase,'PX4_FAILSAFE')
        self.assertEqual(self.node.dtc_action,5)
        self.assertFalse(self.fixture.commands(3000))
    def test_failed_rotor_never_forced_into_mc(self):
        self.plan(); self.node.dtc_mc_safe=True
        self.health(f16=0.)
        self.node.trigger_emergency('test rotor failure')
        self.assertEqual(self.node.emergency_phase,'PX4_FAILSAFE')
        self.assertFalse(self.fixture.commands(3000))
    def test_stale_fw_viability_cannot_commit_after_pusher_fault(self):
        self.plan(); self.node.dtc_mc_safe=self.node.dtc_fw_safe=True
        self.node.dtc_action=4; self.health(f21=0.)
        self.node.trigger_emergency('new pusher failure')
        self.assertEqual(self.node.emergency_phase,'MC_RECOVERY')
        self.assertEqual(self.node.dtc_action,2)
    def test_cached_witness_loses_health_immediately(self):
        self.node.dtc_mc_safe=self.node.dtc_fw_safe=True
        self.node.dtc_last_compute=100.; self.node.dtc_compute_at=100.
        self.health(f21=0.)
        self.node.dtc_update(100.)
        self.assertTrue(self.node.dtc_mc_safe)
        self.assertFalse(self.node.dtc_fw_safe)
    def test_confirmed_fw_hands_off_to_native_loiter(self):
        self.node.emergency_active=True; self.node.emergency_phase='FW_RECOVERY'
        self.node.emergency_reason='test'; self.fixture.refresh(vehicle_type=2,in_transition_mode=False,nav_state=4)
        self.assertTrue(self.node.dtc_emergency_loop(100.))
        self.assertEqual(self.node.emergency_phase,'FW_LOITER')
        self.assertTrue(self.fixture.commands(17))
    def test_unknown_model_node_starts_without_crashing(self):
        node=self.legacy.safety_module.SafetyMonitor()
        self.assertTrue(node.dtc_model_error)
        self.assertIsNone(node.dtc_engine)
    def test_packet_output_separate_from_status_topic(self):
        self.node.dtc_publish_decision(100.)
        p=self.node.dtc_decision_pub.messages[-1]
        self.assertEqual((p.id,bytes(p.name).rstrip(b'\x00')),(38100,b'VT_DTC_IN'))
        self.assertEqual(len(p.data),58)
        self.assertTrue(all(math.isfinite(x) for x in p.data))
    def test_sequence_restart_seeds_from_echo(self):
        from test_generator_ros_adapter import Message
        f=self.node.dtc_feedback[:]; f[10]=500.
        self.node.dtc_feedback_callback(Message(id=38101,name=list(b'VT_DTC_OU\x00'),data=f,timestamp=1000))
        self.node.dtc_publish_decision(100.)
        self.assertEqual(self.node.dtc_decision_pub.messages[-1].data[2],501.)
    def test_sideways_state_not_accepted_by_longitudinal_solver(self):
        self.fixture.refresh(vx=10.,vy=2.)
        self.assertIsNone(self.node.dtc_current_state(100.,400.))
    def test_recovery_retains_fixed_corridor_after_generator_stops(self):
        self.plan(); self.node.dtc_mc_safe=True
        self.node.trigger_emergency('test')
        end=list(self.node.transition_plan['end'])
        self.fixture.now+=1.
        self.fixture.refresh(vx=10.,vehicle_type=2,in_transition_mode=True)
        self.health(); self.node.last_airspeed_stamp=self.fixture.now
        self.node.dtc_update(self.fixture.now)
        self.assertEqual(self.node.dtc_reason,'TRANSITION_DISTANCE_OK')
        self.assertEqual(self.node.transition_plan['end'],end)
        self.assertTrue(self.node.dtc_mc_safe)
    def test_mc_mode_waiting_for_blend_brakes_in_velocity_mode(self):
        self.node.emergency_active=True; self.node.emergency_phase='MC_RECOVERY'
        self.node.emergency_reason='test'; self.node.emergency_phase_at=100.
        self.node.emergency_z=-30.; self.node.dtc_feedback[1]=2.
        self.fixture.refresh(vx=4.,vehicle_type=1,in_transition_mode=False)
        self.assertTrue(self.node.dtc_emergency_loop(100.))
        msg=self.node.safety_trajectory_pub.messages[-1]
        self.assertTrue(all(math.isnan(x) for x in msg.position))
        self.assertLess(msg.velocity[0],4.)
    def test_fw_loiter_unconfirmed_keeps_streaming(self):
        self.node.emergency_active=True; self.node.emergency_phase='FW_RECOVERY'
        self.node.emergency_reason='test'; self.node.emergency_phase_at=100.; self.node.emergency_z=-30.
        self.fixture.refresh(vx=22.,vehicle_type=2,in_transition_mode=False)
        self.assertTrue(self.node.dtc_emergency_loop(100.))
        self.assertEqual(self.node.emergency_phase,'FW_RECOVERY')
        self.assertTrue(self.node.safety_trajectory_pub.messages)
    def test_fw_recovery_mux_can_stream_but_native_handoff_cannot(self):
        from test_generator_ros_adapter import Message,local,status
        mux=self.legacy.mux_module.SetpointMux()
        mux.local_position_callback(local()); mux.vehicle_status_callback(status(vehicle_type=2))
        mux.safety_status_callback(Message(data='EMERGENCY_FW_RECOVERY|test'))
        self.node.emergency_z=-30.; self.node.publish_emergency_setpoint(100.)
        mux.safety_sp_callback(self.node.safety_trajectory_pub.messages[-1])
        self.assertIsNotNone(mux.select_setpoint()[0])
        mux.safety_status_callback(Message(data='EMERGENCY_PX4_FAILSAFE|test'))
        self.assertIsNone(mux.select_setpoint()[0])

if __name__=='__main__': unittest.main()
