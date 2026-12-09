#!/usr/bin/env python3
"""Run hardware-free emergency regression tests and save reviewable evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import unittest
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'test'),str(ROOT)]

class RecordedResult(unittest.TextTestResult):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.records=[]
    def startTest(self,test):
        self.started=time.perf_counter()
        super().startTest(test)
    def record(self,test,status,detail=''):
        self.records.append(dict(test=test.id(),status=status,seconds=time.perf_counter()-self.started,detail=detail))
    def addSuccess(self,test):
        super().addSuccess(test); self.record(test,'passed')
    def addFailure(self,test,err):
        super().addFailure(test,err); self.record(test,'failure',self._exc_info_to_string(err,test))
    def addError(self,test,err):
        super().addError(test,err); self.record(test,'error',self._exc_info_to_string(err,test))
    def addSkip(self,test,reason):
        super().addSkip(test,reason); self.record(test,'skipped',reason)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',default='/tmp/drone-emergency-test-results')
    p.add_argument('--emergency-only',action='store_true')
    a=p.parse_args()
    out=Path(a.output_dir).resolve(); out.mkdir(parents=True,exist_ok=True)
    os.environ['EMERGENCY_TEST_ARTIFACT_DIR']=str(out)
    names=['test_emergency_landing'] if a.emergency_only else [
        'test_generator_mission','test_generator_ros_adapter','test_safety','test_dtc','test_emergency_landing',
        'test_simulation_profile']
    suite=unittest.defaultTestLoader.loadTestsFromNames(names)
    start=time.perf_counter()
    result=unittest.TextTestRunner(verbosity=2,resultclass=RecordedResult).run(suite)
    elapsed=time.perf_counter()-start
    source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest()
        for folder in ('drone_control','test') for f in (ROOT/folder).glob('*.py')}
    report=dict(tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),
        skipped=len(result.skipped),passed=result.testsRun-len(result.failures)-len(result.errors)-len(result.skipped),
        successful=result.wasSuccessful(),wall_seconds=elapsed,source_hashes=source_hashes,cases=result.records,
        validation_scope='Production ROS callback/state-machine integration with transport doubles and bounded point-mass plant',
        not_validated=['Live ROS/DDS','Full PX4 firmware/SITL','6DOF aerodynamics','Real propulsion','Actual airframe DTC'],
        test_model='SYNTHETIC_TEST_ONLY, isolated temporary file, never replaces flight config')
    (out/'summary.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    xml=ET.Element('testsuite',name='emergency_landing',tests=str(result.testsRun),
        failures=str(len(result.failures)),errors=str(len(result.errors)),skipped=str(len(result.skipped)),time=str(elapsed))
    for row in result.records:
        classname,name=row['test'].rsplit('.',1)
        case=ET.SubElement(xml,'testcase',classname=classname,name=name,time=str(row['seconds']))
        if row['status']!='passed': ET.SubElement(case,row['status']).text=row['detail']
    ET.ElementTree(xml).write(out/'junit.xml',encoding='utf-8',xml_declaration=True)
    print(f'EVIDENCE: {out}; tests={result.testsRun}, failures={len(result.failures)}, errors={len(result.errors)}')
    return 0 if result.wasSuccessful() else 1

if __name__=='__main__': raise SystemExit(main())
