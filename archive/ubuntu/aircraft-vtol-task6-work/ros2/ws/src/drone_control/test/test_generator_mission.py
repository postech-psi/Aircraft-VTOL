"""Deterministic mission/fault scenarios; no ROS, PX4 or flight required."""
import math
import sys
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

# Transport doubles let the consolidated original module be imported without ROS.
from test_generator_ros_adapter import install_transport_doubles
with patch.dict(sys.modules, install_transport_doubles()):
    from drone_control.generator_tracking import (
        AdaptiveLookaheadFollower, make_straight_path, Command, Decision,
        MissionConfig, MissionController, _ControlState as MissionState, Telemetry)
sys.modules.pop('drone_control.generator_tracking', None)


def test_config(**updates):
    base = MissionConfig(surfaceless_firmware_confirmed=True, min_airspeed_mps=10.0,
                         max_airspeed_mps=20.0, transition_corridor_length_m=80.0,
                         geofence_radius_m=1000.0)
    return replace(base, **updates)


def line_route(points, _cfg):
    return np.vstack([make_straight_path(a, b, 2.0)[:-1] for a, b in zip(points, points[1:])]
                     + [points[-1:]])


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.t = Telemetry(position=np.zeros(3), velocity=np.zeros(3), yaw=0.0,
                           roll=0.0, pitch=0.0, local_valid=True,
                           vehicle_type='MC', armed=True, offboard=True,
                           airspeed=0.0, airspeed_valid=True, reset_counters=(0, 0, 0))
        self.engine = MissionController(test_config(), line_route)
        self.engine.set_mission('GENERATOR_OUTBOUND', self.now, self.t)

    def tick(self, count=1, refresh=True, mission=True):
        for _ in range(count):
            self.now += 0.05
            if refresh:
                self.t.local_at = self.t.status_at = self.t.attitude_at = self.t.airspeed_at = self.now
            if mission:
                self.engine.set_mission(self.engine.mission, self.now, self.t)
            result = self.engine.tick(self.now, self.t)
        return result

    def ready(self):
        self.tick(60)
        self.assertEqual(self.engine.state, MissionState.TAKEOFF_MC)

    def front(self):
        self.ready()
        goal = self.engine.origin + np.array([0, 8, -30])
        self.t.position = goal
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.PREPARE_FW)
        self.t.position = self.engine.stage.copy()
        self.t.yaw = math.atan2(*self.engine.direction[::-1])
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)
        return self.tick()

    def fixed_wing(self):
        self.front()
        self.t.vehicle_type = 'FW'
        self.t.airspeed = 12.0
        self.t.velocity[:2] = self.engine.direction * 12
        self.t.position[:2] = self.engine.stage[:2] + self.engine.direction * 20
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.FOLLOW_FW)

    def test_default_configuration_blocks_before_arm(self):
        self.engine = MissionController(MissionConfig(), line_route)
        self.engine.set_mission('GENERATOR_OUTBOUND', self.now, self.t)
        self.t.armed = self.t.offboard = False
        decision = self.tick(100)
        self.assertEqual(decision.status, 'GENERATOR_BLOCKED')
        self.assertFalse(decision.commands)
        self.assertIsNone(decision.position)

    def test_airspeed_and_corridor_must_be_configured(self):
        for cfg in (test_config(min_airspeed_mps=0), test_config(max_airspeed_mps=11),
                    test_config(transition_corridor_length_m=0), test_config(cruise_airspeed_mps=math.nan)):
            self.assertTrue(cfg.errors())

    def test_zero_airspeed_is_valid_while_hovering(self):
        self.front()
        self.assertEqual(self.t.airspeed, 0)

    def test_original_named_waypoint_coordinates_are_preserved(self):
        points = MissionConfig().named_waypoints_ned()
        expected = {'WP1': [0, 8, -30], 'WP2': [50, 0, -30],
                    'WP3': [100, 40, -30], 'WP4': [150, 40, -30],
                    'WP5': [100, 0, -30], 'REP': [10, 30, -5]}
        self.assertEqual(set(points), set(expected))
        for name, position in expected.items():
            np.testing.assert_array_equal(points[name], position)

    def test_named_waypoints_use_start_origin_and_drive_takeoff_goal(self):
        self.t.position = np.array([20.0, -10.0, 3.0])
        self.ready()
        np.testing.assert_array_equal(self.engine.waypoint('WP1'), [20, -2, -27])
        np.testing.assert_array_equal(self.engine.waypoint('REP'), [30, 20, -2])
        self.t.position = self.engine.waypoint('WP1')
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.PREPARE_FW)
        np.testing.assert_array_equal(self.engine.entry, self.engine.waypoint('WP2'))

    def test_status_watchdog_allows_normal_two_hertz_publication(self):
        self.ready()
        out = self.tick()
        for _ in range(16):
            status_at = self.t.status_at
            self.now += .05
            self.t.local_at = self.t.attitude_at = self.t.airspeed_at = self.now
            self.t.status_at = status_at
            self.engine.set_mission(self.engine.mission, self.now, self.t)
            out = self.engine.tick(self.now, self.t)
        self.assertEqual(self.engine.state, MissionState.TAKEOFF_MC)
        self.assertFalse(out.abort)
        for _ in range(16):
            self.now += .05
            self.t.local_at = self.t.attitude_at = self.t.airspeed_at = self.now
            self.engine.set_mission(self.engine.mission, self.now, self.t)
            out = self.engine.tick(self.now, self.t)
        self.assertTrue(out.abort)
        self.assertIsNone(out.position)

    def test_actual_arm_and_offboard_required(self):
        self.t.offboard = self.t.armed = False
        out = self.tick(40)
        self.assertEqual(self.engine.state, MissionState.WAIT_READY)
        self.assertEqual(self.engine.pending.command.name, 'offboard')
        self.engine.ack('offboard', 0, self.now)
        self.tick(10)
        self.assertEqual(self.engine.state, MissionState.WAIT_READY)
        self.t.offboard = True
        self.tick()
        self.assertEqual(self.engine.pending.command.name, 'arm')
        self.engine.ack('arm', 0, self.now)
        self.tick(5)
        self.assertEqual(self.engine.state, MissionState.WAIT_READY)
        self.t.armed = True
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.TAKEOFF_MC)

    def test_delayed_telemetry_still_requires_setpoint_prestream(self):
        self.t.offboard = self.t.armed = False
        self.tick(60, refresh=False)
        out = self.tick(20)
        self.assertEqual(self.engine.state, MissionState.WAIT_READY)
        self.assertFalse(out.commands)
        self.assertIsNone(self.engine.pending)
        self.tick(13)
        self.assertEqual(self.engine.pending.command.name, 'offboard')

    def test_initial_sitl_heading_alignment_keeps_takeoff_and_waits_for_valid_heading(self):
        self.engine.cfg = replace(self.engine.cfg, allow_takeoff_heading_alignment=True)
        self.ready()
        origin = self.engine.origin.copy()
        self.t.position = origin + np.array([.29, 1.51, -1.63])
        self.t.reset_counters = (0, 0, 1)
        self.t.heading_good_for_control = False
        self.t.heading_reset_delta = math.radians(-15.)
        result = self.tick()
        self.assertEqual(self.engine.state, MissionState.TAKEOFF_MC)
        self.assertEqual(self.engine.reset_counters, (0, 0, 1))
        np.testing.assert_array_equal(self.engine.origin, origin)
        self.assertTrue(math.isnan(result.yaw))
        self.t.position = self.engine.waypoint('WP1')
        self.tick(30)
        self.assertEqual(self.engine.state, MissionState.TAKEOFF_MC)
        self.t.heading_good_for_control = True
        self.tick(30)
        self.assertEqual(self.engine.state, MissionState.PREPARE_FW)

    def test_additional_or_position_reset_still_aborts_during_sitl_takeoff(self):
        for counters in ((0, 0, 2), (1, 0, 2)):
            with self.subTest(counters=counters):
                self.setUp()
                self.engine.cfg = replace(self.engine.cfg, allow_takeoff_heading_alignment=True)
                self.ready()
                self.t.position = self.engine.origin + np.array([0., 0., -1.6])
                self.t.heading_good_for_control = False
                self.t.heading_reset_delta = math.radians(-15.)
                self.t.reset_counters = (0, 0, 1)
                self.tick()
                self.t.reset_counters = counters
                self.tick()
                self.assertEqual(self.engine.failure, 'ESTIMATOR_LOCAL_FRAME_RESET')

    def test_frame_reset_while_waiting_for_arm_aborts(self):
        self.t.offboard = self.t.armed = False
        self.tick(10)
        self.t.reset_counters = (1, 0, 0)
        out = self.tick()
        self.assertTrue(out.abort)
        self.assertFalse(out.commands)
        self.assertIn('LOCAL_FRAME_RESET', out.reason)

    def test_mc_recovery_cannot_wait_forever_for_braking(self):
        self.ready()
        self.t.velocity[0] = 3.0
        self.engine.fail('TEST_FAULT', self.now, self.t)
        out = self.tick(410)
        self.assertTrue(out.abort)
        self.assertIsNone(out.position)
        self.assertEqual(self.engine.state, MissionState.FAILED)
        self.assertIn('MC_BRAKE_TIMEOUT', self.engine.failure)

    def test_front_transition_is_not_completed_by_elapsed_time(self):
        self.front()
        self.engine.ack('transition', 0, self.now)
        self.tick(160)  # Beyond the old seven-second timer.
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)

    def test_ack_alone_does_not_complete_transition(self):
        self.front()
        self.engine.ack('transition', 0, self.now)
        self.tick(25)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)

    def test_fw_state_and_airspeed_must_both_be_valid(self):
        self.front()
        self.t.vehicle_type = 'FW'
        self.t.airspeed = 8
        self.tick(10)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)
        self.t.airspeed = 12
        self.t.in_transition = True
        self.tick(25)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)
        self.t.in_transition = False
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.FOLLOW_FW)

    def test_stability_window_resets_on_mode_flapping(self):
        self.front()
        self.t.vehicle_type = 'FW'
        self.t.airspeed = 12
        self.tick(12)
        self.t.in_transition = True
        self.tick()
        self.t.in_transition = False
        self.tick(12)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)

    def test_command_retries_are_bounded(self):
        out = Decision()
        for instant in (1, 2, 3):
            self.assertIsNone(self.engine.request(Command('transition', 4), instant, out))
        self.assertEqual(len(out.commands), 3)
        self.assertIn('ACK_TIMEOUT', self.engine.request(Command('transition', 4), 4, out))

    def test_wrong_or_unsent_ack_is_ignored(self):
        self.engine.ack('transition', 2, self.now)
        self.front()
        self.engine.ack('arm', 2, self.now)
        self.assertFalse(self.engine.pending.rejected)

    def test_rejected_transition_never_starts_fw_tracking(self):
        self.front()
        self.engine.ack('transition', 2, self.now)
        self.tick()
        self.assertIn(self.engine.state, (MissionState.ABORT_TO_MC, MissionState.FAILED))
        self.assertIn('COMMAND_REJECTED', self.engine.failure)

    def test_corridor_exhaustion_aborts(self):
        self.front()
        self.t.in_transition = self.t.transition_to_fw = True
        self.t.position[:2] = self.engine.stage[:2] + self.engine.direction * 70
        out = self.tick()
        self.assertEqual(self.engine.state, MissionState.ABORT_TO_MC)
        self.assertIn('CORRIDOR_EXHAUSTED', out.reason)
        self.assertEqual(out.commands[-1], Command('transition', 3))

    def test_forward_transition_preserves_cruise_altitude(self):
        self.front()
        out = self.tick()
        self.assertEqual(out.position[2], self.engine.origin[2] - 30)

    def test_fw_completion_with_low_airspeed_recovers_without_waiting_twenty_seconds(self):
        self.front()
        self.t.vehicle_type = 'FW'
        self.t.airspeed = 8
        out = self.tick(23)
        self.assertEqual(self.engine.state, MissionState.ABORT_TO_MC)
        self.assertIn('UNSAFE_AIRSPEED', out.reason)

    def test_stale_telemetry_suppresses_setpoints(self):
        self.ready()
        out = self.tick(12, refresh=False)
        self.assertTrue(out.abort)
        self.assertIsNone(out.position)
        self.assertEqual(self.engine.state, MissionState.FAILED)

    def test_mission_heartbeat_loss_is_a_fault(self):
        self.ready()
        self.tick(25, mission=False)
        self.assertIn('MISSION_HEARTBEAT', self.engine.failure)

    def test_ekf_reset_is_not_silently_rebased(self):
        self.ready()
        old_origin = self.engine.origin.copy()
        self.t.reset_counters = (1, 0, 0)
        self.tick()
        np.testing.assert_array_equal(old_origin, self.engine.origin)
        self.assertIn('LOCAL_FRAME_RESET', self.engine.failure)

    def test_control_timing_gap_is_a_fault(self):
        self.ready()
        self.now += 1
        self.tick()
        self.assertIn('CONTROL_TIMING_GAP', self.engine.failure)

    def test_bad_airspeed_during_fw_requests_mc_recovery(self):
        self.fixed_wing()
        self.t.airspeed_valid = False
        out = self.tick(23)
        self.assertEqual(self.engine.state, MissionState.ABORT_TO_MC)
        self.assertIn('AIRSPEED', self.engine.failure)
        self.assertIsNotNone(out.position)
        self.assertGreater(np.dot(out.position[:2] - self.t.position[:2], self.engine.direction), 0)

    def test_px4_failsafe_is_not_overridden(self):
        self.fixed_wing()
        self.t.failsafe = True
        out = self.tick()
        self.assertTrue(out.abort)
        self.assertIsNone(out.position)
        self.assertFalse(out.commands)

    def test_back_transition_holds_height_until_mc_and_slow(self):
        self.fixed_wing()
        self.engine.transition_z = -30.0
        self.engine.enter(MissionState.TRANSITION_MC, self.now, self.t)
        out = self.tick()
        self.assertEqual(out.position[2], -30)
        self.t.vehicle_type = 'MC'
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.TRANSITION_MC)  # Still fast.
        self.t.velocity[:] = 0
        self.tick(23)
        self.assertEqual(self.engine.state, MissionState.MC_APPROACH)
        out = self.tick()
        self.assertLess(out.position[2], -29)  # Rate-limited descent, no jump to -5.

    def test_mc_confirmation_latches_braking_goal_instead_of_chasing_forward(self):
        self.fixed_wing()
        self.engine.transition_z = -30.
        self.engine.enter(MissionState.TRANSITION_MC, self.now, self.t)
        self.t.vehicle_type = 'MC'
        first = self.tick().position.copy()
        self.t.position[:2] += self.engine.direction * 2
        second = self.tick().position.copy()
        np.testing.assert_array_equal(first, second)

    def test_complete_outbound_handoff_is_mc_and_persistent(self):
        self.ready()
        self.engine.enter(MissionState.MC_APPROACH, self.now, self.t)
        self.t.position = self.engine.origin + np.array([10, 30, -5])
        out = self.tick(24)
        self.assertEqual(self.engine.state, MissionState.DONE)
        out = self.tick()
        self.assertEqual(out.status, 'GENERATOR_OUTBOUND_DONE')
        np.testing.assert_array_equal(out.position, self.t.position)
        self.t.position += np.array([0.1, 0.1, 0])
        out2 = self.tick()
        np.testing.assert_array_equal(out2.position, out.position)

    def test_return_has_fresh_timer_and_mc_preparation(self):
        self.ready()
        self.t.position = self.engine.origin + np.array([10, 30, -5])
        self.now += 40
        self.engine.set_mission('GENERATOR_RETURN', self.now, self.t)
        self.engine.last_tick = self.now
        self.assertEqual(self.engine.started_at, self.now)
        out = self.tick()
        self.assertEqual(self.engine.state, MissionState.PREPARE_FW)
        self.assertFalse(out.commands)
        self.assertLess(out.position[2], -5)
        self.assertEqual(self.engine.entry[2], -30)

    def test_return_without_outbound_is_rejected(self):
        engine = MissionController(test_config(), line_route)
        engine.set_mission('GENERATOR_RETURN', self.now, self.t)
        self.assertIn('RETURN_WITHOUT_VALID_OUTBOUND', engine.failure)

    def test_routes_precomputed_before_arming(self):
        calls = []
        def builder(points, cfg):
            calls.append(points.copy())
            return line_route(points, cfg)
        engine = MissionController(test_config(), builder)
        self.assertEqual(len(calls), 2)
        np.testing.assert_array_equal(calls[0][::-1], calls[1])
        engine.origin = np.zeros(3)
        engine.prepare_route(self.t, self.now)
        self.assertEqual(len(calls), 2)

    def test_mc_goal_slew_is_limited(self):
        self.engine.mc_target = np.zeros(3)
        out = self.engine.mc_position(np.array([100, 100, -30.0]), 0.05, self.t)
        self.assertLessEqual(np.linalg.norm(out[:2]), 1.5 * 0.05 + 1e-9)
        self.assertLessEqual(abs(out[2]), 0.6 * 0.05 + 1e-9)

    def test_invalid_route_is_blocked_before_arm(self):
        engine = MissionController(test_config(), lambda _p, _c: np.array([[math.nan]*3]*2))
        engine.set_mission('GENERATOR_OUTBOUND', self.now, self.t)
        self.engine = engine
        out = self.tick()
        self.assertEqual(out.status, 'GENERATOR_BLOCKED')
        self.assertFalse(out.commands)

    def test_complete_outbound_and_return_state_sequence(self):
        self.fixed_wing()
        for returning in (False, True):
            self.engine.follower.progress_s = self.engine.follower.total_length - 1
            self.t.position = self.engine.route[-1].copy()
            self.tick()
            self.assertEqual(self.engine.state, MissionState.TRANSITION_MC)
            self.t.vehicle_type = 'MC'
            self.t.in_transition = False
            self.t.velocity[:] = 0
            self.t.airspeed = 0
            self.tick(23)
            self.assertEqual(self.engine.state, MissionState.MC_APPROACH)
            offset = (0, 8) if returning else (10, 30)
            self.t.position = self.engine.origin + np.array([*offset, -5])
            self.tick(23)
            self.assertEqual(self.engine.state, MissionState.DONE)
            out = self.tick()
            self.assertEqual(out.status, 'ARRIVED_WP1' if returning else 'GENERATOR_OUTBOUND_DONE')
            if not returning:
                self.engine.set_mission('RESCUE_APPROACH', self.now, self.t)
                self.tick(30)
                self.engine.set_mission('GENERATOR_RETURN', self.now, self.t)
                self.t.position = self.engine.stage.copy()
                self.t.yaw = math.atan2(*self.engine.direction[::-1])
                self.tick(23)
                self.assertEqual(self.engine.state, MissionState.TRANSITION_FW)
                self.tick()
                self.t.vehicle_type = 'FW'
                self.t.airspeed = 12
                self.t.velocity[:2] = self.engine.direction * 12
                self.t.position[:2] = self.engine.stage[:2] + self.engine.direction * 20
                self.tick(23)
                self.assertEqual(self.engine.state, MissionState.FOLLOW_FW)


class PathTests(unittest.TestCase):
    def test_real_dubins_outbound_and_return_at_conservative_bank(self):
        engine = MissionController(test_config())
        self.assertEqual(engine.route_error, '')
        self.assertEqual(len(engine.route_cache), 2)
        for route in engine.route_cache.values():
            self.assertTrue(np.all(np.isfinite(route)))
            self.assertGreater(len(route), 20)

    def test_impossible_internal_tangent_is_not_a_candidate(self):
        from drone_control.DubinsAirplaneFunctions_cleaned import computeDubinsRSL, computeDubinsLSR
        for function in (computeDubinsRSL, computeDubinsLSR):
            self.assertTrue(math.isinf(function(40., np.zeros(3), np.array([1., 0., 0.]), 0., 0.)))

    def test_strict_dubins_failure_does_not_turn_into_straight_line(self):
        from unittest.mock import patch
        from drone_control.fw_path_generator import generate_fw_generated_path
        points = np.column_stack((np.asarray(test_config().waypoint_offsets_ne), np.full(4, -30)))
        with patch('drone_control.fw_path_generator.generate_fixedwing_dubins_path', side_effect=ValueError('infeasible')):
            with self.assertRaisesRegex(ValueError, 'Dubins route failed'):
                generate_fw_generated_path(*points, allow_straight_fallback=False)

    def test_nan_and_collapsed_paths_are_rejected(self):
        for path in ([[0, 0, 0], [0, 0, math.nan]], [[0, 0, 0], [0, 0, 0]]):
            with self.assertRaises(ValueError):
                AdaptiveLookaheadFollower(np.array(path, dtype=float))

    def test_projection_endpoint_does_not_bypass_altitude(self):
        follower = AdaptiveLookaheadFollower(np.array([[0, 0, -30], [20, 0, -30]]), finish_radius=2,
                                             finish_altitude_radius=1)
        follower.progress_s = follower.total_length
        result = follower.update(np.array([20, 0, -5]), np.zeros(3))
        self.assertFalse(result.finished)

    def test_crossing_does_not_skip_to_later_lap(self):
        path = np.array([[0, 0, -30], [100, 0, -30], [100, 100, -30], [0, 0, -30], [0, 100, -30]])
        follower = AdaptiveLookaheadFollower(path)
        follower.update(np.array([0, 0, -30]), np.array([12, 0, 0]))
        self.assertLess(follower.progress_s, 2)

    def test_vertical_route_progress_uses_three_dimensions(self):
        follower = AdaptiveLookaheadFollower(np.array([[0, 0, -30], [0, 0, -5]]))
        follower.update(np.array([0, 0, -29]), np.array([0, 0, 0.6]))
        self.assertGreater(follower.progress_s, 0)

    def test_remaining_route_required_at_same_start_and_end(self):
        path = np.array([[0, 0, -30], [100, 0, -30], [100, 100, -30], [0, 0, -30]])
        result = AdaptiveLookaheadFollower(path).update(path[0], np.zeros(3))
        self.assertFalse(result.finished)


if __name__ == '__main__':
    unittest.main()
