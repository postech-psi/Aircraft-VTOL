"""The supplied 7 kg geometry must produce a usable, explicitly assumed SITL profile."""
from dataclasses import fields
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from drone_control.dtc_reachability import DtcModel,DtcReachability,DtcState,G

ROOT=Path(__file__).resolve().parents[1]


def load_parameters(path):
    # Only scalar keys are needed here; actual ROS launch/YAML is checked in ROS.
    parameters={}
    for line in path.read_text().splitlines():
        content=line.split('#')[0].strip()
        if ':' not in content: continue
        name,value=content.split(':',1); value=value.strip()
        if not value: continue
        if value in ('true','false'): value=value=='true'
        else:
            try: value=float(value)
            except ValueError: continue
        parameters[name]=value
    return parameters


class SimulationModelTests(unittest.TestCase):
    def setUp(self):
        self.model=DtcModel.from_mapping(json.loads((ROOT/'config/dtc_airframe.json').read_text()))
        self.specs=json.loads((ROOT/'config/airframe_specs_sim.json').read_text())

    def test_supplied_mass_wing_and_rotor_thrust_used(self):
        self.assertEqual(self.model.mass_kg,7.)
        self.assertAlmostEqual(self.model.wing_area_m2,1.7*.25)
        self.assertAlmostEqual(self.model.rotor_max_thrust_n,7.*G*1.9)
        self.assertFalse(self.model.validated)
        self.assertFalse(self.specs['flight_validated'])

    def test_nominal_speeds_have_both_recovery_witnesses(self):
        m=self.model; engine=DtcReachability(m)
        for speed in (0.,5.,10.,18.,20.,25.):
            with self.subTest(speed=speed):
                lift=.5*m.rho_min*speed**2*m.wing_area_m2*m.cl0_min
                rotor=max(m.rotor_attitude_floor,(m.mass_kg*G-lift)/m.rotor_max_thrust_n)
                state=DtcState(speed,speed,30.,0.,0.,rotor,0.,390.)
                region,mc,fw=engine.classify(state,require_validated=False)
                self.assertEqual(region,'OVERLAP')
                self.assertLess(mc.distance_m,390.)
                self.assertLess(fw.distance_m,390.)

    def test_unvalidated_profile_still_rejected_for_flight(self):
        state=DtcState(0.,0.,30.,0.,0.,1/1.9,0.,390.)
        self.assertEqual(DtcReachability(self.model).evaluate(state,'FW').reason,'DTC_MODEL_NOT_VALIDATED')

    def test_simulation_mission_config_and_route_usable(self):
        from test_generator_ros_adapter import install_transport_doubles
        import importlib,sys
        with patch.dict(sys.modules,install_transport_doubles()):
            module=importlib.import_module('drone_control.generator_tracking')
            params=load_parameters(ROOT/'config/generator_tracking_sim.yaml')
            allowed={f.name for f in fields(module.MissionConfig)}
            config=module.MissionConfig(**{k:v for k,v in params.items() if k in allowed})
            self.assertEqual(config.errors(),[])
            controller=module.MissionController(config)
            self.assertEqual(controller.route_error,'')
            self.assertEqual(set(controller.route_cache),{False,True})
            self.assertLess(math.tan(math.radians(config.max_bank_deg)),.3)
            waypoints = config.named_waypoints_ned()
            for returning, route in controller.route_cache.items():
                tangent = route[1, :2] - route[0, :2]
                stage = route[0, :2] - tangent * (config.transition_corridor_length_m / math.hypot(*tangent))
                start = waypoints['REP' if returning else 'WP1'][:2]
                travel_s = math.dist(start, stage) / config.mc_command_speed_xy_mps
                self.assertLess(travel_s + config.stable_time_s, config.preparation_timeout_s)


class SimulationReadinessTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from test_safety import SafetyTests
        cls.legacy=SafetyTests
        cls.legacy.setUpClass()

    @classmethod
    def tearDownClass(cls): cls.legacy.tearDownClass()

    def setUp(self):
        from test_generator_ros_adapter import Node
        original=Node.declare_parameter
        model_path=str(ROOT/'config/dtc_airframe.json')
        def declare(node,name,value):
            if name=='simulation_mode': value=True
            if name=='dtc_model_file': value=model_path
            original(node,name,value)
        self.fixture=self.legacy()
        with patch.object(Node,'declare_parameter',declare): self.fixture.setUp()
        self.node=self.fixture.node
        self.node.require_dtc_safety=True

    def tearDown(self): self.fixture.tearDown()

    def test_simulation_loads_assumptions_without_faking_validation(self):
        self.assertTrue(self.node.simulation_mode)
        self.assertFalse(self.node.dtc_model.validated)
        self.assertEqual(self.node.dtc_model_error,'')
        self.node.simulation_mode=False
        self.assertEqual(self.node.dtc_model_validation_error(self.node.dtc_model),'DTC_MODEL_UNVALIDATED')

    def test_simulation_does_not_bypass_px4_feedback(self):
        self.node.dtc_update(self.fixture.now)
        self.assertTrue(self.node.dtc_ready_pub.messages[-1].data.startswith('BLOCKED'))
        f=[0.]*58
        for i in (0,8,9,12,13,14,16,21): f[i]=1.
        f[22:29]=[.3,.6,.15,.5,.3,.4,.1]
        self.node.dtc_feedback=f; self.node.dtc_feedback_at=self.fixture.now
        self.node.dtc_update(self.fixture.now)
        self.assertEqual(self.node.dtc_ready_pub.messages[-1].data,'READY')
        f[16]=0.
        self.node.dtc_update(self.fixture.now)
        self.assertTrue(self.node.dtc_ready_pub.messages[-1].data.startswith('BLOCKED'))

if __name__=='__main__': unittest.main()
