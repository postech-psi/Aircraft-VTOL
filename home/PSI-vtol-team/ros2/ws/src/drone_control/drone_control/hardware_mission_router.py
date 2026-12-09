"""Select one hardware VTOL mission using the existing PX4 connection."""
import signal
import subprocess
import time
from px4_msgs.msg import VehicleStatus, VehicleLandDetected
from rclpy.qos import qos_profile_sensor_data

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String


class Gateway(Node):
    def __init__(self):
        super().__init__('mission_start_router')
        self.status = self.create_publisher(String, '/mission/router/status', 10)
        self.reply = self.create_publisher(String, '/mission/router/reply', 10)
        self.create_subscription(String, '/mission/start', self.select, 10)
        self.create_subscription(String, '/mission/abort', self.abort, 10)
        self.child = None
        self.selection = None
        self.sent = self.was_armed = False
        self.waiting = float('-inf')
        self.stable_since = None
        self.stage = None
        self.vtol = None
        self.ready = self.ground = self.disarmed = float('-inf')
        self.vehicle_snapshot = None
        self.land_snapshot = None
        self.sent_at = float('-inf')
        self.start = self.create_publisher(String, '/mission/integrated_start', 10)
        self.create_subscription(String, '/safety/ready', self.on_ready, 10)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.on_land, qos_profile_sensor_data)
        for topic in ('/mission4/status','/wp1_transition_land/status','/mission_test_tr/status'):
            self.create_subscription(String,topic,self.on_mission_status,10)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.on_vehicle, qos_profile_sensor_data)
        self.create_timer(.2, self.run_local)
        self.previous_status = None
        self.get_logger().info('Mission selector listening on /mission/start')
        self.get_logger().info('Missions: 4 (MC + pusher assist), 4 DTC, 5, 6, SJ1, SJ1 LEGACY, FW MISSION')
        self.create_timer(1., self.report_status)

    def select(self, msg):
        command = ' '.join(msg.data.strip().upper().replace('_', ' ').split())
        if command.replace(' ', '') in ('MISSION4', 'MISSION5', 'MISSION6'):
            command = command[-1]
        supported = ('4', '4 DTC', '5', '6', 'SJ1', 'SJ1 LEGACY', 'FW MISSION')
        if self.selection:
            self.get_logger().warn('BUSY ' + self.selection)
            return
        if command not in supported:
            self.reply.publish(String(data=command + '|UNKNOWN_MISSION'))
            return
        now = time.monotonic()
        if now - min(self.ground, self.disarmed) >= 2:
            self.get_logger().warn(
                'Start rejected. Landed-state age=%.2fs, disarmed MC VTOL state age=%.2fs, vehicle=%r, land=%r'
                % (now-self.ground, now-self.disarmed, self.vehicle_snapshot, self.land_snapshot))
            return
        self.child = subprocess.Popen([
            'ros2', 'launch', 'drone_control', 'transition_hardware_profile.launch.py',
            'mission:=' + command], start_new_session=True)
        self.selection = command
        self.deadline = now + 120
        self.ready = self.waiting = float('-inf')
        self.stable_since = None
        self.stage = self.vtol = None
        self.sent = self.was_armed = False
        self.get_logger().info(command + ' 선택: 실기체 준비 중')
        self.reply.publish(String(data=command + '|PREPARING'))

    def on_mission_status(self, msg):
        if msg.data == 'WAIT_START':
            self.waiting = time.monotonic()
        elif msg.data.startswith('WAIT_TELEMETRY'):
            self.waiting = float('-inf')
            if msg.data != getattr(self, 'last_pose_report', None):
                self.last_pose_report = msg.data
                self.get_logger().warn('Start blocked by pose: ' + msg.data)
        elif msg.data.startswith('START_REJECTED'):
            self.get_logger().error(msg.data)

    def report_status(self):
        if self.selection:
            self.status.publish(String(data=('ACTIVE ' if self.sent else 'PREPARING ') + self.selection))
        else:
            self.status.publish(String(data='WAIT_START'))

    def on_ready(self, msg):
        self.ready = time.monotonic() if msg.data == 'READY' else float('-inf')
        previous = getattr(self, 'last_ready_report', None)
        if msg.data != previous:
            self.last_ready_report = msg.data
            if msg.data == 'READY':
                self.get_logger().info('Safety READY')
            else:
                self.get_logger().warn('Start blocked by safety: ' + msg.data)

    def on_land(self,msg):
        self.land_snapshot = {"landed": bool(msg.landed)}
        self.ground = time.monotonic() if msg.landed else float('-inf')

    def on_vehicle(self,msg):
        self.vehicle_snapshot = {"arming_state": int(msg.arming_state), "is_vtol": bool(msg.is_vtol),
                                 "vehicle_type": int(msg.vehicle_type), "in_transition_mode": bool(msg.in_transition_mode),
                                 "failsafe": bool(msg.failsafe)}
        now = time.monotonic()
        self.disarmed = (now if msg.arming_state == VehicleStatus.ARMING_STATE_DISARMED
                         and msg.is_vtol and not msg.in_transition_mode
                         and msg.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                         and not msg.failsafe else float('-inf'))
        if not self.sent:
            return
        self.was_armed |= msg.arming_state == 2
        state = (msg.vehicle_type, bool(msg.in_transition_mode), bool(msg.in_transition_to_fw))
        if state != self.vtol:
            if state[1]:
                self.stage = '정천이' if state[2] else '역천이'
                self.get_logger().info(self.stage+' 시작 (PX4)')
            elif self.stage:
                success = msg.vehicle_type == (2 if self.stage == '정천이' else 1)
                self.get_logger().info(self.stage+(' 완료' if success else ' 중단')+' (PX4)')
                self.stage = None
            self.vtol = state

    def run_local(self):
        if not self.selection:
            return
        now = time.monotonic()
        if self.child.poll() is not None:
            self.get_logger().error('Mission launch exited: '+str(self.child.returncode))
            self.close_local()
        elif self.sent:
            if self.was_armed and now-max(float('-inf'),min(self.disarmed,self.ground)) < 2:
                self.get_logger().info('착지 및 무장 해제 확인')
                self.close_local()
            elif not self.was_armed and now - self.sent_at > 60:
                # START was sent but the vehicle never armed (e.g. Offboard/arm refused).
                self.get_logger().error('시작 후 60초 동안 ARM되지 않음: 미션을 닫습니다')
                self.close_local()
        elif now > self.deadline:
            self.get_logger().error('Start expired waiting for fresh ground, disarmed, safety READY and subscriber')
            self.close_local()
        elif (now-min(self.ready,self.ground,self.disarmed)<2 and self.start.get_subscription_count()
              and (self.selection in ('6','START') or now-self.waiting<1)):
            if self.stable_since is None:
                self.stable_since = now
            if now-self.stable_since < 3:
                return
            self.start.publish(String(data='SJ1' if self.selection=='SJ1' else 'START'))
            self.sent = True
            self.sent_at = now
            self.get_logger().info(self.selection+' 시작 명령 전달')
        else:
            self.stable_since = None

    def close_local(self):
        if self.child and self.child.poll() is None:
            if self.sent and self.was_armed and time.monotonic()-min(self.ground, self.disarmed) >= 2:
                self.get_logger().error('비행 중 미션·안전 노드를 유지합니다. /mission/abort로 중단하세요.')
                return
            self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.get_logger().error('미션 노드 종료 대기 초과. 새 미션 실행을 차단합니다.')
                return
        self.child = self.selection = None
        self.sent = False

    def abort(self, msg):
        if msg.data.strip().upper().split('|')[0] in ('STOP', 'ABORT', 'FAILSAFE'):
            if self.selection and not self.sent:
                self.close_local()




def main(args=None):
    rclpy.init(args=args)
    node = Gateway()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close_local()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
