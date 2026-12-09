#!/usr/bin/env python3
"""Offline witness grid; deliberately never interpolates unsafe holes away."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_control.dtc_reachability import DtcModel, DtcState, DtcReachability, G

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--height',type=float,default=30.)
    p.add_argument('--remaining',type=float,required=True)
    p.add_argument('--speeds',default='0,5,10,15,20,25')
    p.add_argument('--vertical-speeds',default='-1,0,1')
    p.add_argument('--allow-unvalidated',action='store_true',help='Offline research only; cannot create flight validation')
    a=p.parse_args()
    raw=Path(a.model).read_bytes()
    model=DtcModel.from_mapping(json.loads(raw))
    engine=DtcReachability(model)
    rows=[]
    for speed in map(float,a.speeds.split(',')):
        for vz in map(float,a.vertical_speeds.split(',')):
            lift=.25*(model.rho_min+model.rho_max)*speed**2*model.wing_area_m2*.5*(model.cl0_min+model.cl0_max)
            rotor=min(1.,max(model.rotor_attitude_floor,(model.mass_kg*G-lift)/model.rotor_max_thrust_n))
            # These are hypothetical grid initial states, not flight telemetry.
            state=DtcState(speed,speed,a.height,vz,0.,rotor,0.,a.remaining)
            region,mc,fw=engine.classify(state,not a.allow_unvalidated)
            row=dict(state=asdict(state),region=region,mc=asdict(mc),fw=asdict(fw))
            rows.append(row)
    def finite(value):
        if isinstance(value,float) and not __import__('math').isfinite(value): return None
        if isinstance(value,dict): return {k:finite(v) for k,v in value.items()}
        if isinstance(value,list): return [finite(v) for v in value]
        return value
    output=dict(schema=1,method='finite_policy_vertex_witness_inner_approximation',flight_certified=False,
        model_sha256=hashlib.sha256(raw).hexdigest(),model_validated=model.validated,
        requires_continuous_and_6dof_validation=True,rows=rows)
    Path(a.output).write_text(json.dumps(finite(output),indent=2,allow_nan=False)+'\n')
    print(f'{len(rows)} grid states written; flight_certified=False')

if __name__=='__main__': main()
