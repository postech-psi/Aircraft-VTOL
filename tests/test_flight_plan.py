from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from psi_vtol.flight.mission import Flight, Sample
from psi_vtol.flight.plan import Plan

ROOT = Path(__file__).resolve().parents[1]


def start(plan):
    flight = Flight(plan)
    t = Sample(10., np.array([15., -11., 2.]), False, False, False, False, False)
    flight.tick(t)
    armed = replace(t, armed=True, offboard=True, time=12.)
    flight.tick(armed)
    return flight, armed


def test_generic_plan_holds_at_each_destination_and_lands_off_home():
    plan = Plan.load(ROOT / "flight_plans/offset_landing.yaml")
    assert plan.field_size is None
    flight, armed = start(plan)
    home = armed.position.copy()
    t = replace(armed, time=20., position=home - [0, 0, 5])
    flight.tick(t)
    np.testing.assert_allclose(flight.tick(t).position, t.position + [0, 8, 0])
    east = replace(t, time=25., position=t.position + [0, 7.3, 0])
    flight.tick(east)
    assert flight.phase == "HOVER" and flight.step_index == 2
    np.testing.assert_allclose(flight.tick(east).position, t.position + [0, 8, 0])
    flight.tick(replace(east, time=27.))
    np.testing.assert_allclose(flight.track.path.track[0], [0, 8])
    flight.tick(replace(t, time=31., position=t.position + [6, 8, 0]))
    target = t.position + [6, 3, 0]
    at_target = replace(t, time=35., position=target)
    flight.tick(at_target)
    assert flight.step_index == 4 and flight.phase == "HOVER"
    np.testing.assert_allclose(flight.tick(at_target).position, target)
    flight.tick(replace(at_target, time=37.))
    out = flight.tick(replace(at_target, time=37.1))
    np.testing.assert_allclose(out.position, target)
    assert out.command == "land"


def test_consecutive_gotos_can_change_height_and_labels_do_not_control_execution():
    plan = Plan.parse({"steps": [{"takeoff": 4}, {"goto": [2, 0]}, {"goto": [2, 0, 8], "label": "second"},
                                 {"hold": 1}, {"hold": 3}, "land"]})
    flight, armed = start(plan)
    t = replace(armed, time=20., position=armed.position - [0, 0, 4])
    flight.tick(t)
    at_point = replace(t, position=t.position + [2, 0, 0])
    flight.tick(at_point)
    np.testing.assert_allclose(flight.tick(at_point).position, at_point.position - [0, 0, 4])
    assert flight.phase == "second"
    high = replace(at_point, position=at_point.position - [0, 0, 4])
    flight.tick(high)
    flight.tick(replace(high, time=21.))
    assert flight.phase == "HOVER" and flight.step_index == 4
    flight.tick(replace(high, time=23.9))
    assert flight.action == "hold"
    flight.tick(replace(high, time=24.))
    assert flight.action == "land"


def test_repeated_transitions_follow_px4_state_and_use_each_new_heading():
    plan = Plan.parse({"transition_px4": {"FW_AIRSPD_TRIM": 12},
                       "steps": [{"takeoff": 8}, {"transition_fw": 90}, {"cruise": 2}, "transition_mc",
                                 {"transition_fw": 0}, {"cruise": 2}, "transition_mc", "land"]})
    flight, armed = start(plan)
    mc = replace(armed, time=20., position=armed.position - [0, 0, 8])
    flight.tick(mc)
    for heading, now in (([0, 12, 0], 25.), ([12, 0, 0], 35.)):
        assert flight.tick(replace(mc, time=now)).command == "fw"
        out = flight.tick(replace(mc, time=now + .1, transitioning=True))
        np.testing.assert_allclose(out.velocity, heading, atol=1e-12)
        flight.tick(replace(mc, time=now + 1, fw=True))
        flight.tick(replace(mc, time=now + 3, fw=True))
        assert flight.tick(replace(mc, time=now + 3.1, fw=True)).command == "mc"
        flight.tick(replace(mc, time=now + 4, transitioning=True))
        flight.tick(replace(mc, time=now + 5))
    assert flight.action == "land"


def test_short_takeoff_waits_for_an_actual_climb():
    flight, ground = start(Plan.parse({"steps": [{"takeoff": 0.4}, "land"]}))
    flight.tick(replace(ground, time=13.))
    assert flight.action == "takeoff"
    flight.tick(replace(ground, time=17., position=ground.position - [0, 0, .3]))
    assert flight.action == "land"


def test_only_wing_steps_use_the_airframe_profile_and_the_plan_can_override_it(tmp_path):
    profile = tmp_path / "airframe.yaml"
    profile.write_text("FW_AIRSPD_TRIM: 12\nFW_AIRSPD_MAX: 14\nVT_F_TRANS_THR: 0.32\n")
    plan = {"steps": [{"takeoff": 10}, {"transition_fw": 0}, {"cruise": 3}, "transition_mc", "land"],
            "transition_px4": {"FW_AIRSPD_TRIM": 13}}
    assert Plan.parse(plan, px4_defaults=profile).px4 == {
        "FW_AIRSPD_TRIM": 13, "FW_AIRSPD_MAX": 14, "VT_F_TRANS_THR": 0.32}
    profile.write_text("invalid YAML: [")
    assert not Plan.parse({"steps": [{"takeoff": 5}, "land"]}, px4_defaults=profile).px4


def test_named_hover_does_not_require_a_task6_course(monkeypatch, tmp_path):
    from task6_minimal import config
    from task6_minimal.mission import Mission
    monkeypatch.setattr(config, "COURSE", tmp_path / "no-course.yaml")
    assert Mission("hover").height == 5


@pytest.mark.parametrize("middle", [[{"cruise": 3}], ["transition_mc"], [{"transition_fw": 45}],
                                    [{"transition_fw": 45}, {"goto": [2, 3]}, "transition_mc"]])
def test_mode_incompatible_plans_are_rejected_before_connecting(middle):
    with pytest.raises(ValueError):
        Plan.parse({"steps": [{"takeoff": 4}, *middle, "land"], "transition_px4": {"FW_AIRSPD_TRIM": 12}})
