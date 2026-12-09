from dataclasses import replace

import numpy as np
import pytest

from task6_minimal.evaluate import assess, field_margins
from task6_minimal.mission import CONFIG, Mission, Sample, read_config


def start(stage="task6", config=CONFIG):
    mission = Mission(stage, config)
    ground = Sample(10., np.array([12., -7., 2.]), False, False, False, False, False)
    assert mission.tick(ground).command is None
    assert mission.tick(replace(ground, time=11.6)).command == "offboard"
    assert mission.tick(replace(ground, time=12., offboard=True)).command == "arm"
    armed = replace(ground, time=13., position=ground.position + 0.1, armed=True, offboard=True)
    mission.tick(armed)
    airborne = replace(armed, time=20., position=armed.position - [0, 0, mission.height])
    return mission, airborne


@pytest.mark.parametrize("stage,next_phase", [("hover", "HOVER"), ("move", "MOVE"),
                                              ("transition", "POSITION_START"), ("task6", "TRACK")])
def test_climb_finishes_on_height_alone(stage, next_phase):
    mission, t = start(stage)
    mission.tick(replace(t, position=t.position + [1.7, -0.9, 0.51]))
    assert mission.phase == "CLIMB"
    mission.tick(replace(t, time=21., position=t.position + [1.7, -0.9, 0.49]))
    assert mission.phase == next_phase


def test_hover_clock_does_not_restart_after_drift(tmp_path):
    cfg = tmp_path / "hover.yaml"
    cfg.write_text("hover_height_m: 3\nhover_seconds: 2\nwaypoints_ne_m: []\n")
    mission, t = start("hover", cfg)
    mission.tick(t)
    assert mission.height == 3
    mission.tick(replace(t, time=21.9, position=t.position + [0.8, 0., 0.7]))
    assert mission.phase == "HOVER"
    mission.tick(replace(t, time=22.))
    assert mission.phase == "LAND"


def test_move_returns_to_measured_origin_then_delegates_land():
    mission, t = start("move")
    mission.tick(t)
    goal = mission.tick(replace(t, time=21.)).position
    np.testing.assert_allclose(goal, t.position + [0., 10., 0.])
    mission.tick(replace(t, time=23., position=goal + [0., 0.9, 0.9]))
    assert mission.phase == "RETURN"
    near_home = replace(t, time=28., position=t.position + [0.9, 0., 0.])
    np.testing.assert_allclose(mission.tick(near_home).position, t.position)
    assert mission.tick(replace(t, time=29.)).command == "land"
    assert mission.tick(replace(t, time=30., offboard=False, landing=True)).position is None
    mission.tick(replace(t, time=31., armed=False, offboard=False, landing=True))
    assert mission.phase == "DONE"


def test_default_flies_directly_and_keeps_tracking_through_the_waypoints():
    mission, t = start()
    mission.tick(t)
    out = mission.tick(replace(t, time=21.))
    wp1, wp2 = mission.track.waypoints
    assert mission.phase == "TRACK" and out.command is None
    assert np.all(np.isnan(out.position[:2])) and out.position[2] == t.position[2]
    np.testing.assert_allclose(out.velocity[:2], wp1 / np.linalg.norm(wp1))
    assert np.isnan(out.velocity[2])
    out = mission.tick(replace(t, time=35., position=t.position + [*wp1, 0.]))
    assert mission.track.passed == 1 and out.command is None
    np.testing.assert_allclose(out.velocity[:2], [0., -3.])
    out = mission.tick(replace(t, time=52., position=t.position + [*wp2, 0.]))
    assert mission.track.passed == 2 and np.linalg.norm(out.velocity[:2]) == pytest.approx(3.)
    out = mission.tick(replace(t, time=63., position=t.position + [2., 1., 0.]))
    assert mission.phase == "TRACK" and 0. < np.linalg.norm(out.velocity[:2]) < 3.
    mission.tick(replace(t, time=66., position=t.position + [.9, 0., 0.]))
    assert mission.phase == "LAND"


def test_extending_reversing_and_crossing_the_route_needs_only_config(tmp_path):
    cfg = tmp_path / "three.yaml"
    cfg.write_text("waypoints_ne_m: [[12, 0], [-12, 0], [0, 10]]\nhover_seconds: 0\nspeed_mps: 0\n")
    mission, t = start(config=cfg)
    mission.tick(t)
    track = mission.track
    # The return leg crosses the origin halfway through the mission.
    for position, expected in [([0, 0], 0), ([12, 0], 1), ([0, 0], 1), ([-12, 0], 2), ([0, 10], 3)]:
        vel = track.velocity(np.asarray(position), 10.)
        assert track.passed == expected and np.linalg.norm(vel) == pytest.approx(3.)
    np.testing.assert_allclose(track.velocity(np.zeros(2), 15.), [0., 0.])
    assert track.returning


def test_legacy_configuration_imports_only_its_named_route_points(tmp_path):
    cfg = tmp_path / "legacy.yaml"
    cfg.write_text("route_ne_m: [[1, 0], [2, 0], [3, 0]]\ngate_indices: [2, 0]\n")
    assert read_config(cfg)["waypoints_ne_m"] == [[3, 0], [1, 0]]
    cfg.write_text("route_ne_m: [[-12, 4], [5, 9], [2, 6], [1, 2]]\n")
    assert read_config(cfg)["waypoints_ne_m"] == [[2, 6], [1, 2]]
    cfg.write_text("route_ne_m: []\n")
    assert Mission("hover", cfg).height == 5.


def stage_transition(config=CONFIG):
    mission, mc = start("transition", config)
    mission.tick(mc)
    mc = replace(mc, position=mc.position + [*mission.start, 0.] + np.array([.9, 0., 0.]))
    mission.tick(replace(mc, time=27.2))
    assert mission.phase == "FRONT"
    assert mission.tick(replace(mc, time=27.5)).command == "fw"
    return mission, mc


@pytest.mark.parametrize("settings,entry,cruise", [
    ("transition_px4: {VT_ARSP_TRANS: 11.6}", 11.6, 12.0),
    ("speed_mps: 12.3", 11.9, 12.3),
    ("speed_mps: 12.3\ntransition_px4: {FW_AIRSPD_TRIM: 13.0, FW_AIRSPD_MAX: 13.5}", 11.9, 13.0),
])
def test_transition_speed_settings_reach_the_path_command(tmp_path, settings, entry, cruise):
    cfg = tmp_path / "speed.yaml"
    cfg.write_text(settings)
    assert read_config(cfg, "transition")["transition_px4"]["VT_ARSP_TRANS"] == entry
    mission, mc = stage_transition(cfg)
    out = mission.tick(replace(mc, time=29., transitioning=True))
    np.testing.assert_allclose(out.velocity, [*(cruise * mission.direction), 0.])
    mission.tick(replace(mc, time=32., fw=True))
    out = mission.tick(replace(mc, time=33., fw=True))
    np.testing.assert_allclose(out.velocity, [*(cruise * mission.direction), 0.])


@pytest.mark.parametrize("settings,reason", [
    ("{FW_AIRSPD_TRIM: 13.0}", "FW_AIRSPD_MAX"),
    ("{VT_ARSP_TRANS: 9.0}", "VT_ARSP_BLEND"),
    ("{FW_AIRSPD_TRIM: null}", "FW_AIRSPD_TRIM"),
    ("{FW_AIRSPD_TRMI: 12.0}", "FW_AIRSPD_TRMI"),
    ("null", "YAML mapping"),
])
def test_only_the_transition_stage_validates_its_px4_settings(tmp_path, settings, reason):
    cfg = tmp_path / "transition.yaml"
    cfg.write_text(f"transition_px4: {settings}\n")
    with pytest.raises(ValueError, match=reason):
        Mission("transition", cfg)
    assert Mission("hover", cfg).height == 5.


def test_separate_transition_waits_for_both_px4_mode_changes():
    mission, mc = stage_transition()
    assert mission.tick(replace(mc, time=28.)).command == "fw"
    mission.tick(replace(mc, time=29., transitioning=True))
    assert mission.phase == "FRONT"
    fw = replace(mc, fw=True)
    mission.tick(replace(fw, time=32.))
    mission.tick(replace(fw, time=32. + mission.straight_time))
    assert mission.phase == "BACK" and mission.tick(replace(fw, time=35.)).command == "mc"
    mission.tick(replace(mc, time=36., transitioning=True))
    assert mission.phase == "BACK"
    mission.tick(replace(mc, time=38.))
    assert mission.phase == "RETURN"


def test_cancelled_transition_is_not_requested_again():
    mission, mc = stage_transition()
    assert mission.tick(replace(mc, time=28.)).command == "fw"
    mission.tick(replace(mc, time=29., transitioning=True))
    assert mission.tick(replace(mc, time=30.)).command is None
    assert mission.failure == "PX4 cancelled FRONT transition"


@pytest.mark.parametrize("changed", [dict(offboard=False), dict(fw=True), dict(transitioning=True), dict(failsafe=True)])
def test_default_stops_on_loss_of_px4_mode(changed):
    mission, t = start()
    mission.tick(t)
    assert mission.tick(replace(t, **changed)).position is None
    assert mission.phase == "FAILED"


def test_premature_disarm_is_not_a_completed_landing():
    mission, t = start("hover")
    mission.tick(t)
    mission.tick(replace(t, time=27.))
    mission.tick(replace(t, time=28., armed=False))
    assert mission.phase == "FAILED"


def test_landing_event_alone_cannot_pass_a_flight(tmp_path):
    (tmp_path / "mission.yaml").write_text(CONFIG.read_text(encoding="utf-8"), encoding="utf-8")
    (tmp_path / "events.jsonl").write_text('{"phase":"DONE"}\n', encoding="utf-8")
    log = tmp_path / "log" / "day" / "flight.ulg"
    log.parent.mkdir(parents=True)
    log.touch()
    assert not assess(tmp_path, "hover")["checks"]["mission_completed"]


def test_field_dimensions_are_full_lengths_in_north_east_order():
    xy = np.array([[40., -50.], [-40.1, 0.], [0., 50.1]])
    np.testing.assert_allclose(field_margins(xy, [80, 100]), [[0, 0], [-0.1, 50], [40, -0.1]])
