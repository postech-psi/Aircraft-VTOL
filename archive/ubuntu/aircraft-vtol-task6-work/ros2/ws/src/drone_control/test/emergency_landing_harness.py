"""Deterministic transport/plant harness; never connects to ROS or hardware.

Executes production safety, DTC search, mux, generator and supervision callbacks.
PX4 ACK/mode/blend/landing responses and vehicle dynamics are simulated here.
This bounded point-mass plant is NOT PX4 SITL, 6DOF, or motor certification.
"""
from dataclasses import asdict
import json
import math
from pathlib import Path
import tempfile
from unittest.mock import patch

from test_generator_ros_adapter import Message,Node,local,status
from test_dtc import MODEL


def norm(v): return math.sqrt(sum(x*x for x in v))
def limited(v, maximum):
    length=norm(v)
    return [x*min(1.,maximum/length) for x in v] if length else list(v)


class LandingRig:
    DT=.05

    def __init__(self, modules, home=(0.,0.,0.), speed=0., yaw=0., fw=False, dtc=True):
        self.now=100.
        self.clock=patch('time.monotonic',side_effect=lambda:self.now)
        self.clock.start()
        self.temp=tempfile.TemporaryDirectory(prefix='emergency-test-')
        model_file=Path(self.temp.name)/'SYNTHETIC_NOT_FLIGHT.json'
        model_file.write_text(json.dumps(asdict(MODEL)))
        declare=Node.declare_parameter
        def parameter(node,name,value):
            declare(node,name,str(model_file) if name=='dtc_model_file' else value)
        with patch.object(Node,'declare_parameter',parameter):
            self.safety=modules.safety_module.SafetyMonitor()
        self.safety.require_dtc_safety=dtc
        self.mux=modules.mux_module.SetpointMux()
        self.generator=modules.generator_module.VTOLMissionManager()
        self.supervision=modules.supervision_module.MissionManager()
        for node in (self.safety,self.mux,self.generator):
            node.get_clock=lambda:Message(now=lambda:Message(nanoseconds=round(self.now*1e9)))
        self.home=list(home)
        self.pos=list(home); self.vel=[0.,0.,0.]; self.acc=[0.,0.,0.]
        self.yaw=yaw; self.roll=self.pitch=0.; self.rates=[0.,0.,0.]
        self.armed=1; self.landed=True; self.vehicle_type=1; self.transition=False
        self.to_fw=False; self.nav_state=14; self.px4_failsafe=False
        self.failure_mask=0; self.power=1.; self.rotors=1.; self.pusher=1.; self.allocator=1.
        self.firmware_action=0; self.send_feedback=True; self.extra_sensor_g=None
        self.frame_counter=0; self.sample=0; self.offsets={}
        self.pending_mc=None; self.mode_delay=.2; self.transition_duration=1.2
        self.command_reject=None; self.auto_mc=True; self.auto_offboard=True
        self.native_land=False; self.native_loiter=False; self.grounded_since=None
        self.history=[]; self.commands=[]; self.dtcs=[]; self.phases=[]
        self.latest_sp=None
        self.refresh()
        self.now+=self.DT; self.armed=2; self.refresh()
        self.now+=3.
        self.pos=[home[0]+60.*math.cos(yaw),home[1]+60.*math.sin(yaw),home[2]-30.]
        self.vel=[speed*math.cos(yaw),speed*math.sin(yaw),0.]
        self.landed=False; self.vehicle_type=2 if fw else 1
        self.refresh()
        if fw:
            self.plan()
        self.safety.control_loop()
        self.wire()

    def close(self):
        self.clock.stop(); self.temp.cleanup()

    def plan(self, length=1000.):
        p=dict(active=True,id='integration-corridor',kind='BACK',start=self.home[:2]+[self.home[2]-30.],
               end=[self.home[0]+length*math.cos(self.yaw),self.home[1]+length*math.sin(self.yaw),self.home[2]-30.],
               target_speed_mps=2.,cross_track_m=20.)
        self.safety.transition_plan_callback(Message(data=json.dumps(p)))

    def refresh(self, drop=()):
        self.sample+=50000
        stamp=round(self.now*1e6)
        p=local(stamp,x=self.pos[0],y=self.pos[1],z=self.pos[2],vx=self.vel[0],vy=self.vel[1],vz=self.vel[2],
                heading=self.yaw,xy_reset_counter=self.frame_counter)
        s=status(stamp,arming_state=self.armed,vehicle_type=self.vehicle_type,in_transition_mode=self.transition,
                 in_transition_to_fw=self.to_fw,nav_state=self.nav_state,failsafe=self.px4_failsafe)
        if 'position' not in drop:
            for n in (self.safety,self.mux,self.generator): n.local_position_callback(p)
        if 'status' not in drop:
            for n in (self.safety,self.mux,self.generator): n.vehicle_status_callback(s)
        cy,sy=math.cos(self.yaw/2),math.sin(self.yaw/2)
        cp,sp=math.cos(self.pitch/2),math.sin(self.pitch/2)
        cr,sr=math.cos(self.roll/2),math.sin(self.roll/2)
        q=[cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]
        w,x,y,z=q
        R=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
           [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
           [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
        if 'attitude' not in drop:
            self.safety.attitude_callback(Message(timestamp=stamp,q=q))
        if 'imu' not in drop:
            a=list(self.acc)
            if self.extra_sensor_g is not None: a=[self.extra_sensor_g*9.80665,0.,0.]
            a[2]-=9.80665
            body=[sum(R[j][i]*a[j] for j in range(3)) for i in range(3)]
            self.safety.angular_velocity_callback(Message(timestamp=stamp+1,gyro_rad=self.rates,
                accelerometer_timestamp_relative=0,accelerometer_clipping=0,accelerometer_m_s2=body))
        if 'airspeed' not in drop:
            self.safety.airspeed_callback(Message(timestamp=stamp,true_airspeed_m_s=norm(self.vel[:2]),
                airspeed_sensor_measurement_valid=True,selected_airspeed_index=1))
        if 'land' not in drop:
            self.safety.land_detected_callback(Message(timestamp=stamp,landed=self.landed))
        if self.send_feedback and 'feedback' not in drop:
            f=[0.]*58
            for i in (0,8,9,12): f[i]=1.
            f[1]=float(self.firmware_action)
            speed=norm(self.vel[:2]); lift=.5*1.225*speed*speed*.425*.4
            f[5]=max(.15,(7*9.80665-lift)/MODEL.rotor_max_thrust_n)
            f[4]=0. if self.pending_mc is not None else .5*1.225*speed*speed*.425*(.04+.06*.4*.4)/40.
            f[10]=float(self.safety.dtc_sequence)
            f[13],f[14],f[15],f[16],f[21]=self.power,self.allocator,float(self.failure_mask),self.rotors,self.pusher
            f[22:29]=[.3,.6,.15,.5,.3,.4,.1]
            self.safety.dtc_feedback_callback(Message(timestamp=stamp,id=38101,name=list(b'VT_DTC_OU\x00'),data=f))
        self.mux.source_callback(Message(data='GENERATOR'))

    def new(self, pub):
        start=self.offsets.get(id(pub),0)
        self.offsets[id(pub)]=len(pub.messages)
        return pub.messages[start:]

    def wire(self):
        for msg in self.new(self.safety.status_pub):
            self.mux.safety_status_callback(msg); self.generator.safety_status_callback(msg)
            code=msg.data.split('|',1)[0]
            phase=code.removeprefix('EMERGENCY_')
            if phase in ('MC_RECOVERY','MC_BRAKE','RETURN_HOME','NAV_LAND','FW_RECOVERY','FW_LOITER','PX4_FAILSAFE'):
                if not self.phases or self.phases[-1][1]!=phase: self.phases.append((self.now,phase))
        for msg in self.new(self.safety.abort_pub): self.supervision.abort_callback(msg)
        for msg in self.new(self.safety.safety_trajectory_pub): self.mux.safety_sp_callback(msg)
        for msg in self.new(self.safety.dtc_decision_pub): self.dtcs.append(list(msg.data))
        for msg in self.new(self.safety.command_pub):
            self.commands.append((self.now,msg.command,msg.param1,msg.param2,list(self.pos)))
            result=self.command_reject if self.command_reject is not None else 0
            self.safety.command_ack_callback(Message(command=msg.command,result=result))
            if result not in (0,5): continue
            if msg.command==3000 and msg.param1==3. and self.pending_mc is None:
                self.pending_mc=self.now; self.firmware_action=3
            elif msg.command==176 and self.auto_offboard: self.nav_state=14
            elif msg.command==21: self.native_land=True; self.nav_state=18
            elif msg.command==17: self.native_loiter=True; self.nav_state=4
        self.generator._control_step()
        self.mux.control_loop()
        outputs=self.new(self.mux.traj_pub)
        if outputs: self.latest_sp=outputs[-1]
        phase=self.safety.emergency_phase
        if not self.phases or self.phases[-1][1]!=phase: self.phases.append((self.now,phase))
        self.history.append(dict(time=self.now,x=self.pos[0],y=self.pos[1],z=self.pos[2],
            vx=self.vel[0],vy=self.vel[1],vz=self.vel[2],extra_g=self.safety.extra_acceleration_g,
            phase=phase,armed=self.armed,landed=self.landed,vehicle_type=self.vehicle_type,
            in_transition=self.transition,dtc_action=self.safety.dtc_action,
            heartbeat_count=len(self.mux.offboard_pub.messages),land_commands=sum(c[1]==21 for c in self.commands)))

    def start_emergency(self):
        self.safety.emergency_command_callback(Message(data='Emergency landing'))
        self.wire()

    def advance(self, dt=None, plant=False, drop=()):
        dt=self.DT if dt is None else dt
        if plant: self.integrate(dt)
        self.now+=dt
        if self.pending_mc is not None and self.auto_mc:
            elapsed=self.now-self.pending_mc
            if elapsed>=self.transition_duration:
                self.vehicle_type=1; self.transition=False
            elif elapsed>=self.mode_delay:
                self.transition=True; self.to_fw=False
            if self.vehicle_type==1 and norm(self.vel[:2])<2.: self.firmware_action=0
        self.refresh(drop)
        self.safety.control_loop()
        self.wire()

    def integrate(self, dt):
        if self.native_land:
            target=[0.,0.,min(.6,max(0.,.8*(self.home[2]-self.pos[2])))]
        elif self.vehicle_type==2:
            speed=max(0.,norm(self.vel[:2])-.8*dt) if self.pending_mc is not None else norm(self.vel[:2])
            target=[speed*math.cos(self.yaw),speed*math.sin(self.yaw),0.]
        elif self.latest_sp is not None and all(math.isfinite(x) for x in self.latest_sp.velocity):
            target=list(self.latest_sp.velocity)
        else: target=[0.,0.,0.]
        acceleration=limited([(t-v)/.25 for t,v in zip(target,self.vel)],2.5)
        old=list(self.vel)
        self.vel=[v+a*dt for v,a in zip(self.vel,acceleration)]
        self.pos=[p+.5*(v0+v1)*dt for p,v0,v1 in zip(self.pos,old,self.vel)]
        self.acc=acceleration
        if self.native_land and abs(self.pos[2]-self.home[2])<.08 and norm(self.vel)<.12:
            self.landed=True
            if self.grounded_since is None: self.grounded_since=self.now
            if self.now-self.grounded_since>1.: self.armed=1  # simulated native auto-disarm

    def run_to_disarm(self, seconds=180.):
        for _ in range(round(seconds/self.DT)):
            self.advance(plant=True)
            if self.armed==1 and self.native_land: return
        raise AssertionError('Native landing/auto-disarm not reached: '+self.safety.emergency_phase)

    def codes(self, code): return [c for c in self.commands if c[1]==code]
