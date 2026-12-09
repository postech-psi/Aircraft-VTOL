"""Production DTC-enabled emergency landing integration and fault tests."""
import math
import csv
import json
import os
from pathlib import Path
import unittest
from test_generator_ros_adapter import Message
import test_safety
from emergency_landing_harness import LandingRig,norm


class EmergencyLandingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): test_safety.SafetyTests.setUpClass()
    @classmethod
    def tearDownClass(cls): test_safety.SafetyTests.tearDownClass()
    def setUp(self): self.rig=None
    def tearDown(self):
        if self.rig:
            try:
                if os.environ.get('EMERGENCY_TEST_ARTIFACT_DIR'):
                    out=Path(os.environ['EMERGENCY_TEST_ARTIFACT_DIR'])/'scenarios'
                    out.mkdir(parents=True,exist_ok=True)
                    name=self._testMethodName
                    with (out/(name+'.csv')).open('w',newline='') as stream:
                        writer=csv.DictWriter(stream,fieldnames=list(self.rig.history[0]))
                        writer.writeheader(); writer.writerows(self.rig.history)
                    summary=dict(test=self.id(),home=self.rig.home,final_position=self.rig.pos,
                        final_velocity=self.rig.vel,phases=self.rig.phases,commands=self.rig.commands,
                        duration_s=self.rig.now-103.05,maximum_extra_g=max(row['extra_g'] for row in self.rig.history),
                        model='SYNTHETIC_TEST_ONLY',physics='bounded_point_mass_response_not_SITL')
                    (out/(name+'.json')).write_text(json.dumps(summary,indent=2))
            finally:
                self.rig.close()
    def rig_for(self, **kw):
        self.rig=LandingRig(test_safety.SafetyTests,**kw)
        return self.rig

    def test_fw_with_recovery_feedback_still_uses_forward_position_until_actual_mc(self):
        r=self.rig_for(fw=True,speed=10.)
        self.assertTrue(r.safety.dtc_mc_safe)
        r.start_emergency()
        r.advance()
        self.assertEqual(r.vehicle_type,2)
        sp=r.safety.safety_trajectory_pub.messages[-1]
        self.assertTrue(all(math.isfinite(x) for x in sp.position),'FW must retain a forward position target')
        self.assertTrue(all(math.isnan(x) for x in sp.velocity),'Do not send MC brake velocity before actual MC')

    def test_rejected_command_cannot_continue_blend_wait_stream(self):
        r=self.rig_for(speed=4.)
        r.start_emergency(); r.firmware_action=3; r.safety.emergency_phase='MC_RECOVERY'
        r.safety.command_ack_callback(Message(command=3000,result=2))
        count=len(r.safety.safety_trajectory_pub.messages)
        r.advance()
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertEqual(len(r.safety.safety_trajectory_pub.messages),count)

    def test_stale_attitude_cannot_continue_blend_wait_stream(self):
        r=self.rig_for(speed=4.)
        r.start_emergency(); r.firmware_action=3; r.safety.emergency_phase='MC_RECOVERY'
        count=len(r.safety.safety_trajectory_pub.messages)
        r.advance(dt=.6,drop=('attitude',))
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertEqual(len(r.safety.safety_trajectory_pub.messages),count)

    def test_mc_blend_wait_reenters_offboard_after_prestream(self):
        r=self.rig_for(speed=4.); r.start_emergency()
        r.safety.emergency_phase='MC_RECOVERY'; r.firmware_action=3; r.nav_state=4
        for _ in range(30): r.advance()
        self.assertTrue(r.codes(176))
        self.assertEqual(r.nav_state,14)

    def test_stale_position_during_blend_wait_falls_back(self):
        r=self.rig_for(speed=4.); r.start_emergency()
        r.safety.emergency_phase='MC_RECOVERY'; r.firmware_action=3
        r.advance(dt=.6,drop=('position',))
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')

    def test_native_failsafe_during_blend_wait_is_respected(self):
        r=self.rig_for(speed=4.); r.start_emergency()
        r.safety.emergency_phase='MC_RECOVERY'; r.firmware_action=3; r.px4_failsafe=True
        r.advance()
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIsNone(r.mux.select_setpoint()[0])

    def test_acceleration_loss_during_blend_wait_falls_back(self):
        r=self.rig_for(speed=4.); r.start_emergency()
        r.safety.emergency_phase='MC_RECOVERY'; r.firmware_action=3
        r.advance(dt=.6,drop=('imu',))
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')

    def assert_landing(self,r):
        r.start_emergency()
        r.run_to_disarm()
        phases=[p[1] for p in r.phases]
        for phase in ('MC_RECOVERY','MC_BRAKE','RETURN_HOME','NAV_LAND','IDLE'):
            self.assertIn(phase,phases)
        ordered=[phases.index(p) for p in ('MC_RECOVERY','MC_BRAKE','RETURN_HOME','NAV_LAND')]
        self.assertEqual(ordered,sorted(ordered))
        first=r.codes(21)[0]
        self.assertLessEqual(math.hypot(first[4][0]-r.home[0],first[4][1]-r.home[1]),2.)
        self.assertLessEqual(math.hypot(r.pos[0]-r.home[0],r.pos[1]-r.home[1]),2.)
        self.assertLess(abs(r.pos[2]-r.home[2]),.1)
        self.assertTrue(r.landed)
        self.assertFalse(r.safety.emergency_active)
        self.assertFalse(r.codes(400),'No ARM or forced DISARM allowed')
        self.assertTrue(r.generator.safety_active,'Old mission stays latched off')
        self.assertEqual(r.supervision.state.name,'FAILSAFE')
        self.assertTrue(all(row['extra_g']<=.3+1e-6 for row in r.history))
        self.assertLess(r.now-103.,180.)

    def test_dtc_enabled_mc_return_and_native_landing(self):
        self.assert_landing(self.rig_for(speed=8.))

    def test_dtc_enabled_fw_backtransition_return_and_native_landing(self):
        self.assert_landing(self.rig_for(fw=True,speed=10.))

    def test_translated_home_and_rotated_heading(self):
        self.assert_landing(self.rig_for(home=(123.,-47.,8.),speed=8.,yaw=math.pi/2))

    def test_commanded_xyz_acceleration_and_jerk_bounds_in_entire_return(self):
        r=self.rig_for(speed=12.)
        r.start_emergency(); r.run_to_disarm()
        messages=[m for m in r.safety.safety_trajectory_pub.messages if all(math.isfinite(x) for x in m.acceleration)]
        self.assertTrue(messages)
        previous=None
        for msg in messages:
            self.assertLessEqual(norm(msg.acceleration),2.+1e-6)
            if previous:
                dt=(msg.timestamp-previous.timestamp)/1e6
                self.assertLessEqual(norm([a-b for a,b in zip(msg.acceleration,previous.acceleration)]),2.*max(.001,dt)+1e-6)
            previous=msg

    def test_no_land_until_command_and_actual_speed_both_settle_at_home(self):
        r=self.rig_for()
        r.start_emergency()
        r.safety.emergency_phase='RETURN_HOME'
        r.pos=r.home[:2]+[r.home[2]-30.]
        r.vel=[0.,0.,0.]
        r.safety.emergency_velocity=[2.,0.,0.]
        for _ in range(10): r.advance()
        self.assertFalse(r.codes(21))

    def test_native_land_handoff_stops_offboard_heartbeat(self):
        r=self.rig_for()
        r.start_emergency(); r.run_to_disarm()
        land=[row for row in r.history if row['phase']=='NAV_LAND']
        self.assertGreater(len(land),10)
        self.assertEqual(len({row['heartbeat_count'] for row in land}),1)

    def test_duplicate_manual_emergency_does_not_restart_return(self):
        r=self.rig_for(speed=8.)
        r.start_emergency(); started=r.safety.emergency_started_at
        for _ in range(10):
            r.advance(plant=True); r.safety.emergency_command_callback(Message(data='Emergency landing'))
        self.assertEqual(r.safety.emergency_started_at,started)

    def test_blend_timeout_is_bounded(self):
        r=self.rig_for(speed=4.)
        r.start_emergency(); r.firmware_action=3; r.safety.emergency_phase='MC_RECOVERY'
        r.advance(dt=20.1)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIn('DTC_BLEND_TIMEOUT',r.safety.emergency_reason)

    def test_mc_status_timeout_with_healthy_feedback_is_bounded(self):
        r=self.rig_for(fw=True,speed=10.); r.auto_mc=False
        r.start_emergency(); r.advance(dt=20.1)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIn('MC_TRANSITION_TIMEOUT',r.safety.emergency_reason)

    def test_offboard_reentry_timeout_falls_back(self):
        r=self.rig_for(); r.nav_state=4; r.auto_offboard=False
        r.start_emergency(); r.advance(dt=20.1)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')

    def test_home_frame_reset_falls_back_without_returning_to_wrong_origin(self):
        r=self.rig_for(); r.start_emergency(); r.frame_counter+=1
        r.advance()
        self.assertFalse(r.safety.emergency_home_valid)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')

    def test_rotor_failure_in_flight_stops_stream_without_forcing_mc(self):
        r=self.rig_for(fw=True,speed=10.)
        r.rotors=0.; r.failure_mask=1
        r.advance()
        self.assertEqual(r.safety.emergency_phase,'PX4_FAILSAFE')
        self.assertFalse(r.codes(3000))
        before=len(r.mux.offboard_pub.messages); r.advance()
        self.assertEqual(len(r.mux.offboard_pub.messages),before)

    def test_safety_feedback_loss_does_not_resume_generator(self):
        r=self.rig_for(); r.start_emergency(); r.send_feedback=False
        r.advance(dt=.4)
        self.assertEqual(r.safety.emergency_phase,'PX4_FAILSAFE')
        self.assertTrue(r.generator.safety_active)
        self.assertIsNone(r.mux.select_setpoint()[0])

    def test_negative_extra_g_abort_active_transition(self):
        r=self.rig_for(fw=True,speed=10.)
        r.extra_sensor_g=-.41; r.advance()
        self.assertTrue(r.safety.emergency_active)
        self.assertEqual(r.safety.dtc_action,3)
        self.assertTrue(r.codes(3000))

    def test_positive_extra_g_abort_active_transition(self):
        r=self.rig_for(fw=True,speed=10.)
        r.extra_sensor_g=.41; r.advance()
        self.assertTrue(r.safety.emergency_active)
        self.assertEqual(r.safety.dtc_action,3)
        self.assertTrue(r.codes(3000))

    def test_return_geofence_is_checked_while_waiting_for_blend(self):
        r=self.rig_for(speed=4.); r.start_emergency()
        r.safety.emergency_phase='MC_RECOVERY'; r.firmware_action=3
        r.pos[0]=r.home[0]+401.
        r.advance()
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIn('RETURN_GEOFENCE',r.safety.emergency_reason)

    def test_stabilization_timeout_falls_back(self):
        r=self.rig_for(speed=8.); r.start_emergency()
        r.advance(dt=40.1)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIn('STABILIZATION_TIMEOUT',r.safety.emergency_reason)

    def test_return_timeout_falls_back(self):
        r=self.rig_for(); r.start_emergency()
        r.safety.emergency_phase='RETURN_HOME'
        r.advance(dt=240.1)
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertIn('RETURN_TIMEOUT',r.safety.emergency_reason)

    def test_unknown_home_does_not_attempt_return(self):
        r=self.rig_for(); r.safety.emergency_home_valid=False
        r.start_emergency()
        self.assertEqual(r.safety.emergency_phase,'NAV_LAND')
        self.assertNotIn('RETURN_HOME',[phase[1] for phase in r.phases])

    def test_high_g_during_return_pauses_home_acceleration(self):
        r=self.rig_for(); r.start_emergency()
        r.safety.emergency_phase='RETURN_HOME'; r.extra_sensor_g=.31
        r.advance()
        self.assertEqual(r.safety.emergency_phase,'RETURN_HOME')
        sp=r.safety.safety_trajectory_pub.messages[-1]
        self.assertAlmostEqual(sp.velocity[0],0.)

    def test_native_landed_confirmation_does_not_force_disarm(self):
        r=self.rig_for(); r.start_emergency(); r.landed=True
        r.advance()
        self.assertFalse(r.codes(400))
        self.assertTrue(r.safety.emergency_active)

    def test_land_command_retry_is_rate_limited(self):
        r=self.rig_for(); r.start_emergency(); r.safety.emergency_phase='NAV_LAND'
        for _ in range(50): r.advance()
        land=r.codes(21)
        self.assertGreaterEqual(len(land),3)
        self.assertTrue(all(b[0]-a[0]>=.5-1e-6 for a,b in zip(land,land[1:])))

if __name__=='__main__': unittest.main()
