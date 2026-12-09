import json
import sys
from dataclasses import fields, replace
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import pytest
import yaml

from drone_control.dtc_reachability import DtcModel, DtcReachability, DtcState


@pytest.fixture(scope='module')
def task6():
    # The older callback tests import these modules against ROS transport doubles.
    with patch.dict(sys.modules):
        from drone_control import task6

        yield task6


@pytest.fixture
def config(task6):
    from drone_control.generator_tracking import MissionConfig

    folder = Path(__file__).resolve().parents[1] / 'config'
    params = {}
    for name in ('generator_tracking_sim.yaml', 'task6_200_sim.yaml'):
        params.update(yaml.safe_load((folder / name).read_text())['generator_tracking']['ros__parameters'])
    params['waypoint_offsets_ne'] = tuple(tuple(point) for point in np.reshape(params['waypoint_offsets_ne'], (4, 2)))
    return MissionConfig(**{field.name: params[field.name] for field in fields(MissionConfig) if field.name in params})


def test_triangle_visits_both_waypoints_in_order(task6, config):
    targets = config.named_waypoints_ned()
    marks = np.array([targets[key] for key in ('WP2', 'WP3', 'WP4', 'WP5')])
    path = task6.corner_route(marks, config)
    assert np.allclose(task6.corner_route(marks[::-1], config)[::-1], path)
    order = [int(np.argmin(np.linalg.norm(path - point, axis=1))) for point in marks]
    assert order == sorted(set(order))
    assert np.allclose(path[order], marks, atol=0.05)
    direct = path[order[1]:order[2] + 1]
    assert np.ptp(direct[:, 0]) < 0.01
    assert np.linalg.norm(direct[-1, :2] - direct[0, :2]) == pytest.approx(84.861646)
    with pytest.raises(ValueError, match='below'):
        task6.corner_route(marks, replace(config, max_airspeed_mps=30))


def test_a_wp2_observation_cannot_finish_without_wp1(task6, config):
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    assert not controller.route_error
    controller.origin = np.array([12, -8, 1])
    controller.prepare_route(Telemetry(position=controller.origin), 0.)
    first, second = controller.waypoint('WP3'), controller.waypoint('WP4')
    assert not controller.fw_route_finished(False, 1, Telemetry(position=second))
    assert controller.hits == 0
    assert not controller.fw_route_finished(False, 2, Telemetry(position=first))
    assert controller.hits == 1
    assert not controller.fw_route_finished(False, 3, Telemetry(position=second))
    assert [hit['event'] for hit in controller.events] == ['WP1_PASSED', 'WP2_PASSED']


def test_reverse_transition_requires_alignment_on_the_return_leg(task6, config):
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    controller.origin = np.zeros(3)
    controller.prepare_route(Telemetry(position=controller.origin), 0.)
    controller.hits = 2
    direction = controller.return_tangent()
    yaw = np.arctan2(direction[1], direction[0])
    speed = np.array([*direction, 0.]) * 12.
    telemetry = Telemetry(position=controller.route[-1], velocity=speed, yaw=yaw, roll=.15)
    assert not controller.fw_route_finished(True, 1, telemetry)
    telemetry.roll = 0.
    telemetry.yaw = yaw - .3
    assert not controller.fw_route_finished(True, 2, telemetry)
    telemetry.yaw = yaw
    assert controller.fw_route_finished(True, 3, telemetry)


def test_px4_setpoint_encodes_the_left_turn_curvature(task6, config):
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    controller.origin = np.zeros(3)
    controller.prepare_route(Telemetry(position=controller.origin), 0.)
    controller.follower.progress_s = 40.
    _, staggered_velocity, acceleration = controller.fw_path_setpoint()
    assert staggered_velocity[0] > 0 and staggered_velocity[1] > 0 and acceleration is None

    controller.follower.progress_s = 90.
    position, velocity, acceleration = controller.fw_path_setpoint()
    assert np.allclose(position, controller.follower.interpolate_at_s(90.))
    north, east = velocity[:2]
    accel_n, accel_e = acceleration[:2]
    curvature = -(north * accel_e - east * accel_n) / np.hypot(north, east)**3
    assert curvature == pytest.approx(-1 / 19, rel=.14)


def test_field_course_keeps_complete_transition_corridors_inside(task6, config):
    from drone_control.field_route import FIELD_MAX_NE, FIELD_MIN_NE, inside_field
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    controller.origin = np.array([12., -8., 1.])
    controller.prepare_route(Telemetry(position=controller.origin.copy()), 0.)
    assert np.allclose(np.subtract(FIELD_MAX_NE, FIELD_MIN_NE), [160, 200])
    assert np.allclose(np.add(FIELD_MAX_NE, FIELD_MIN_NE), [0., 0.])
    assert inside_field(controller.route[:, :2] - controller.origin[:2])

    def check_corners(start, end):
        offset = config.transition_cross_track_m * np.array(
            [-controller.direction[1], controller.direction[0]]
        )
        corners = np.vstack((start + offset, start - offset, end + offset, end - offset))
        assert inside_field(corners - controller.origin[:2])

    front = controller.front_transition_end()
    assert np.allclose(controller.stage[:2], controller.origin[:2], atol=0.01)
    assert controller.direction[0] > 0.0 and controller.direction[1] > 0.0
    assert np.linalg.norm(front - controller.stage) == pytest.approx(121.50, abs=0.02)
    check_corners(controller.stage[:2], front[:2])
    controller.transition_z = float(controller.stage[2])
    assert controller.front_altitude_ok(controller.transition_z - 2.4)
    assert not controller.front_altitude_ok(controller.transition_z + 1.7)
    start = controller.route[-1]
    direction = start[:2] - controller.route[-2, :2]
    controller.direction = direction / np.linalg.norm(direction)
    return_point = start[:2] - controller.origin[:2]
    tangent = controller.route[-2, :2] - controller.origin[:2]
    assert return_point @ controller.direction < -60.0
    assert tangent @ controller.direction < -80.0
    assert np.allclose(return_point, (return_point @ controller.direction) * controller.direction)
    end = controller.back_transition_end(start, 110.0)
    assert np.linalg.norm(end - start) == pytest.approx(110.0)
    check_corners(start[:2], end[:2])


def test_cornering_exit_requests_back_transition_and_waits_for_slow_mc(task6, config):
    from drone_control.generator_tracking import Telemetry, _ControlState

    controller = task6.CorneringController(config)
    controller.origin = np.zeros(3)
    telemetry = Telemetry(position=controller.waypoint('WP2'), velocity=np.array([12., 0., 0.]),
                          yaw=0., roll=0., pitch=0., local_valid=True, vehicle_type='FW',
                          armed=True, offboard=True, airspeed=12., airspeed_valid=True,
                          reset_counters=(0, 0, 0))
    controller.mission = 'GENERATOR_OUTBOUND'
    controller.reset_counters = telemetry.reset_counters
    controller.prepare_route(telemetry, 1.)
    controller.enter(_ControlState.FOLLOW_FW, 1., telemetry)

    def tick(now):
        telemetry.local_at = telemetry.status_at = telemetry.attitude_at = telemetry.airspeed_at = now
        controller.set_mission('GENERATOR_OUTBOUND', now, telemetry)
        return controller.tick(now, telemetry)

    for index, station in enumerate(np.arange(0., controller.follower.total_length, 1.2), 1):
        telemetry.position = controller.follower.interpolate_at_s(station)
        telemetry.yaw = controller.follower.get_yaw_at_s(station)
        telemetry.velocity[:2] = 12. * np.array([np.cos(telemetry.yaw), np.sin(telemetry.yaw)])
        tick(1. + index * .1)
        if controller.state == _ControlState.TRANSITION_MC:
            break
    assert controller.state == _ControlState.TRANSITION_MC
    assert [event['event'] for event in controller.events] == ['FW_ESTABLISHED', 'WP1_PASSED', 'WP2_PASSED']
    now = controller.last_tick
    assert [(cmd.name, cmd.param1) for cmd in tick(now + .1).commands] == [('transition', 3.)]

    telemetry.vehicle_type = 'MC'
    telemetry.velocity[:] = [3., 0., 0.]
    for index in range(2, 15):
        tick(now + index * .1)
    assert controller.state == _ControlState.TRANSITION_MC
    telemetry.velocity[:] = 0.
    for index in range(15, 28):
        tick(now + index * .1)
    assert controller.state == _ControlState.MC_APPROACH
    assert controller.events[-1]['event'] == 'MC_ESTABLISHED'
    telemetry.position = controller.waypoint('REP')
    assert np.array_equal(telemetry.position[:2], controller.origin[:2])
    for index in range(28, 42):
        result = tick(now + index * .1)
    assert controller.state == _ControlState.DONE
    assert result.status == 'GENERATOR_OUTBOUND_DONE'


def test_auto_land_waits_for_px4_land_mode_touchdown_and_disarm(task6, monkeypatch):
    from px4_msgs.msg import VehicleCommand, VehicleStatus

    now = 10.
    monkeypatch.setattr(task6, 'node_time_s', lambda node: now)
    supervisor = Mock(state=task6.MissionState.GENERATOR_OUTBOUND, land_started=None,
                      land_requested=-100., land_mode_seen=False, landed=False,
                      t_vehicle=10., t_landed=10., status_timeout_s=2.)
    status = VehicleStatus(vehicle_type=VehicleStatus.VEHICLE_TYPE_ROTARY_WING,
                           arming_state=VehicleStatus.ARMING_STATE_ARMED,
                           nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD)
    supervisor.vehicle = status
    supervisor.outbound_done.return_value = True

    task6.CorneringSupervisor.control_loop(supervisor)
    supervisor.land_pub.publish.assert_not_called()
    now += .4
    task6.CorneringSupervisor.control_loop(supervisor)
    assert supervisor.land_pub.publish.call_args.args[0].command == VehicleCommand.VEHICLE_CMD_NAV_LAND
    status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    task6.CorneringSupervisor.control_loop(supervisor)
    assert supervisor.land_mode_seen
    supervisor.landed = True
    task6.CorneringSupervisor.control_loop(supervisor)
    supervisor.change_state.assert_not_called()
    status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    task6.CorneringSupervisor.control_loop(supervisor)
    supervisor.change_state.assert_called_once_with(task6.MissionState.MISSION_DONE)
    assert json.loads(supervisor.events_pub.publish.call_args.args[0].data)['event'] == 'LANDED'


def test_roll_in_uses_a_short_lead_and_requires_healthy_airspeed(task6, config):
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    controller.stage = np.zeros(3)
    controller.entry = np.array([250., 0., 0.])
    telemetry = Telemetry(position=np.zeros(3), velocity=np.zeros(3), yaw=0.)
    assert not controller.preparation_ready(True, 1., telemetry)
    assert not controller.preparation_ready(True, 2., telemetry)
    assert np.allclose(controller.front_transition_target(3., telemetry), [.65, 0., 0.])
    telemetry.velocity[0] = 3.
    assert not controller.preparation_ready(False, 4., telemetry)
    telemetry.airspeed_valid = True
    telemetry.airspeed = 3.
    telemetry.airspeed_at = 5.
    assert not controller.preparation_ready(False, 5., telemetry)
    telemetry.airspeed_at = 6.
    assert controller.preparation_ready(False, 6., telemetry)


def test_recovery_witness_uses_the_planned_altitude_boundary():
    path = Path(__file__).resolve().parents[1] / 'config' / 'dtc_airframe_task6_200.json'
    model = DtcModel.from_mapping(json.loads(path.read_text(encoding='utf-8')))
    solver = DtcReachability(model)
    hover = DtcState(0., 0., 20., 0., 0., model.mass_kg * 9.80665 / model.rotor_max_thrust_n, 0., 200.)
    assert solver.evaluate(hover, 'MC', require_validated=False).reachable
    assert not solver.evaluate(replace(hover, height_reference_m=30.), 'MC', require_validated=False).reachable


def test_field_lift_target_reaches_fw_without_reducing_the_speed_or_lift_requirement():
    path = Path(__file__).resolve().parents[1] / 'config' / 'dtc_airframe_task6_200.json'
    model = DtcModel.from_mapping(json.loads(path.read_text(encoding='utf-8')))
    state = DtcState(3.6, 3.7, 30., 0.04, 0., 0.54, 0.04, 135.,
                     height_reference_m=30.)
    result = DtcReachability(model).evaluate(state, 'FW', require_validated=False)
    assert result.reachable and result.distance_m < 70
    too_slow = replace(model, fw_min_true_airspeed_mps=4.5, fw_max_true_airspeed_mps=5.,
                       fw_lift_ramp_start_airspeed_mps=0., fw_transition_speed_target_mps=0.)
    result = DtcReachability(too_slow).evaluate(state, 'FW', require_validated=False)
    assert not result.reachable



def test_forward_confirmation_counts_stable_airspeed_but_requires_fw_mode(task6, config):
    from drone_control.generator_tracking import Telemetry

    controller = task6.CorneringController(config)
    telemetry = Telemetry(vehicle_type='MC', in_transition=True, transition_to_fw=True,
                          airspeed=12.0, airspeed_valid=True)
    for now in (1.0, 1.5, 2.0):
        telemetry.airspeed_at = now
        assert not controller.front_transition_ready(telemetry, now)

    telemetry.vehicle_type = 'FW'
    telemetry.in_transition = False
    assert controller.front_transition_ready(telemetry, 2.1)

    telemetry.airspeed = 13.1
    assert not controller.front_transition_ready(telemetry, 2.2)
    telemetry.airspeed = 12.0
    telemetry.airspeed_at = 2.3
    assert not controller.front_transition_ready(telemetry, 2.3)
